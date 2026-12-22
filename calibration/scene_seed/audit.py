"""Offline only. Check saved candidate paths and estimate panel-only gravity loads."""
import argparse
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from . import __main__ as scene
from ..arm import Arm, arr
from ..core import T, load, save

MASS = 0.184


def segment_base(root, tmp, height_mm=698.):
    """Clip every triangle of the stock pedestal before MuJoCo hull generation."""
    from wrist_review import split
    parent = root.find(".//body[@name='openarm_right_link0']")
    old = parent.find("geom[@name='collision_openarm_body_link0_0']")
    assets = root.find("asset")
    mesh = assets.find("mesh[@name='%s']" % old.get("mesh"))
    raw = Path(mesh.get("file")).read_bytes().replace(b"\r\n", b"\n")
    if hashlib.sha256(raw).hexdigest() != "5f929ca546645e03f83778c1b16e738b7718131ec26acee799ff0d5e66bef4d1":
        raise ValueError("Unknown base mesh; review before splitting")
    lines = raw.decode().splitlines()
    vertices = np.array([l.split()[1:] for l in lines if l.startswith("v ")], float)
    faces = np.array([l.split()[1:] for l in lines if l.startswith("f ")], int)-1
    bottom, rest = split(vertices[faces], 2, .080)
    brace, rest = split(rest, 2, .230)
    middle, top = split(rest, 2, .590)
    for name, polygons in zip(("base_bottom", "base_brace", "base_column", "base_top"),
                              (bottom, brace, middle, top)):
        points = np.unique(np.vstack(polygons), axis=0)
        # OBJ +Z is world up. Keep shoulder and FK fixed; move foot and brace together.
        # Extend the column through the gap, including its original perimeter.
        extension = (height_mm - 698.) / 1000
        if name in ("base_bottom", "base_brace"):
            points[:, 2] -= extension
        elif name == "base_column":
            points[:, 2] -= extension * (.590 - points[:, 2]) / .360
        if name == "base_column" and np.max(abs(points[:, :2])) > .0301:
            raise ValueError("Unexpected column dimensions")
        path = Path(tmp)/(name+".obj")
        # Vertex-only OBJ: MuJoCo computes the convex hull of each full point set.
        path.write_text("".join("v %.14g %.14g %.14g\n" % tuple(p) for p in points))
        ET.SubElement(assets, "mesh", name=name, file=str(path.resolve()))
        ET.SubElement(parent, "geom", dict(old.attrib, name=name, mesh=name, margin=".008"))
    parent.remove(old)


def add_guards(root, arm, panel, world, base, frame, nums, height_mm=698.):
    wb = root.find("worldbody")

    def box(parent, name, pose, half):
        ET.SubElement(parent, "geom", name=name, type="box", size=nums(half),
                      margin=".008", rgba=".9 .45 .12 .19", **frame(pose))

    def offset(x, y, z):
        return T(np.eye(3), [x, y, z])

    # Panel STL coordinates in mm. Overlapping boxes avoid a hull spanning the wrist.
    for name, center, half in [
        ("a4", [0, 0, 5], [149, 106, 5]),
        ("foot", [-3, -70, 10], [46, 14, 10]),
        ("clamp", [-3, -70, 43], [46, 8, 27]),
    ]:
        box(arm, name, panel @ offset(*(np.array(center)/1000)), np.array(half)/1000)
        # MuJoCo normally filters parent-child pairs.
        link6 = root.find(".//body[@name='openarm_right_link6']")
        for g in link6.findall("geom"):
            if g.get("name", "").startswith("collision_"):
                ET.SubElement(root.find("contact"), "pair", geom1=name,
                              geom2=g.get("name"), margin=".008")
    z = base[2, 3]
    height = height_mm / 1000
    box(wb, "column", offset(0, 0, z+(.1-height)/2), [.030, .030, (.1+height)/2])
    box(wb, "support_plane", offset(0, 0, z-height-.01), [1, 1, .01])
    box(wb, "camera_box", world @ offset(0, 0, -.013), [.05, .018, .02])
    box(wb, "mount_est", offset(.062, .035, z-.04), [.04, .032, .075])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=Path("runs/teach_20261222_193649"))
    parser.add_argument("--start-deg", type=float, nargs=7)
    parser.add_argument("--original-base", action="store_true")
    parser.add_argument("--height-mm", type=float, default=698.,
                        help="J1 axis to underside of metal base, not floor")
    args = parser.parse_args()
    if not 698 <= args.height_mm <= 1500 or (args.original_base and args.height_mm != 698):
        parser.error("Expected extended 6060 stand 698..1500 mm; original mesh fixed at 698")
    print("J1 to metal base underside (mm)", args.height_mm)
    folder = args.folder
    d = load(folder/"reference.json")
    c = d["config"]
    report = load(folder/"scene_seed_210x150.json")
    digest = hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest()
    if digest != report["model_sha256"] or digest != d["model_sha256"]:
        raise ValueError("Model mismatch")
    scene.size = [210, 150]
    X, _, panel, _ = scene.pose(d, scene.size)
    if not np.allclose(X, report["B_T_C_seed"]) or report["board_mm"] != scene.size:
        raise ValueError("Regenerate scene_seed report")
    base = Arm(c)
    scene.ArmWorld = base.world
    sim = scene.build(c, X, panel, d["camera"]["rgb"], guards=True,
                      split_base=not args.original_base, height_mm=args.height_mm)
    q = arr(d["q"], 7)
    if not np.allclose(sim.fk(q), d["B_T_G"], atol=1e-5):
        raise ValueError("Reference FK mismatch")
    body = sim.m.body("openarm_right_link7").id
    wrist = float(sim.m.body_mass[body])
    print("Offline wrist + panel (kg)", wrist, "+", MASS, "=", wrist + MASS)
    jac = np.zeros((3, 7))
    com = panel[:3, 3] + panel[:3, 2]*.005

    def check(a, b):
        peak = np.zeros(7)
        total_peak = np.zeros(7)
        minimum = (float("inf"), -1)
        samples = max(2, int(np.ceil(np.max(abs(a-b))/.005))+1)
        for i, v in enumerate(np.linspace(a, b, samples)):
            try:
                sim.check(v)
            except ValueError as exc:
                sim.fk(v)
                contacts = [
                    dict(pair=[sim.m.geom(k).name for k in ct.geom],
                         distance_mm=round(1000*ct.dist, 2),
                         world_mm=np.round(ct.pos*1000, 1).tolist())
                    for ct in sim.d.contact if ct.dist < .006
                    and not all(sim.m.geom_bodyid[k] in (0, 1) for k in ct.geom)
                ]
                return dict(ok=False, sample=i, samples=samples, reason=str(exc),
                            closest=min(contacts, key=lambda x:x["distance_mm"], default=None))
            gap = mj.mj_geomDistance(sim.m, sim.d, sim.m.geom("a4").id,
                                     sim.m.geom("column").id, 2., None)
            minimum = min(minimum, (gap, i))
            point = sim.d.xpos[body] + sim.d.xmat[body].reshape(3, 3) @ com
            mj.mj_jac(sim.m, sim.d, jac, None, point, body)
            peak = np.maximum(peak, np.abs(MASS*9.81*jac[2]))
            total = abs(sim.d.qfrc_bias + MASS*9.81*jac[2])
            total_peak = np.maximum(total_peak, total)
            if np.any(total > .85*sim.limits):
                return dict(ok=False, sample=i, samples=samples, reason="Estimated torque")
        return dict(ok=True, samples=samples, extra_peak_Nm=peak, gravity_peak_Nm=total_peak,
                    a4_column_min_mm=round(minimum[0]*1000, 2), min_sample=minimum[1])

    result = dict(offline_only=True, mass_kg=MASS, bare_wrist_kg=wrist, assumed_com_link7_m=com,
                  reference=check(q, q), approach=None, excursions=[])
    print("Reference", result["reference"])
    if args.start_deg is not None:
        start = np.deg2rad(arr(args.start_deg, 7))
        result["approach"] = dict(start_deg=args.start_deg, **check(start, q))
        print("Approach", result["approach"])
    if result["reference"]["ok"]:
        for i, pose in enumerate(report["preview_only"], 1):
            r = check(q, arr(pose["q"], 7))
            result["excursions"].append(dict(index=i, **r))
            if not r["ok"]:
                print("Rejected", i, r["reason"])
    result["base_model"] = "original" if args.original_base else "segmented"
    result["height_mm"] = args.height_mm
    dest = folder/("offline_audit_original.json" if args.original_base else "offline_audit.json")
    if args.height_mm != 698:
        dest = folder/f"offline_audit_{args.height_mm:g}mm.json"
    save(dest, result)
    print("Passed", sum(r["ok"] for r in result["excursions"]), "/", len(result["excursions"]))
    print("OFFLINE ONLY. Approximate guards and COM. No hardware authorization.", dest)


if __name__ == "__main__":
    main()
