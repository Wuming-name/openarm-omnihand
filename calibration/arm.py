"""Right-arm kinematics and offline trajectory screening."""

from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
from .core import T, inv, vec, R, transform
from scipy.optimize import least_squares


def numbers(v):
    return " ".join(map(str, v))


def arr(v, n):
    x = np.asarray(v, float)
    if x.shape != (n,) or not np.isfinite(x).all():
        raise ValueError("请核实实测配置 " + str(v))
    return x


def review(c):
    if c.get("live_reviewed") is not True or c["dimensions_verified"] is not True:
        raise ValueError("未复核关节、机械支撑、板尺寸及碰撞模型")
    if not c["serial"] or not c["obstacles_world_xyz_halfsize"]:
        raise ValueError("缺少相机序列号或环境障碍物")
    arr(c["start_q_rad"], 7)
    arr(c["mount_center_in_link7_m"], 3)
    arr(c["mount_xyz_deg"], 3)
    if not np.all(arr(c["mount_half_size_m"], 3) >= [0.1485, 0.105, 0.004]):
        raise ValueError("请覆盖整块板和连接件")
    if (
        not 0 < c["link7_total_mass_kg"] < 4
        or np.linalg.norm(arr(c["link7_com_m"], 3)) > 0.45
    ):
        raise ValueError("核实末端总质量与质心")


class Arm:
    def __init__(self, c):
        path = Path(c["model"]).resolve()
        root = ET.parse(path).getroot()
        from rl_ppo.model import apply_wrist_decomposition

        directory = path.parent / root.find("compiler").attrib.pop("meshdir")
        for mesh in root.findall("asset/mesh"):
            mesh.set("file", str(directory / mesh.get("file")))
        apply_wrist_decomposition(root)
        assets = {}
        for mesh in root.findall("asset/mesh"):
            f = Path(mesh.get("file"))
            assets[f.name] = f.read_bytes()
            mesh.set("file", f.name)
        root.find("option").set("gravity", "0 0 -9.81")
        for tag in ("actuator", "equality", "keyframe"):
            if root.find(tag) is not None:
                root.remove(root.find(tag))
        end = root.find(".//body[@name='openarm_right_link7']")
        for e in list(end):
            if e.tag == "body" or "omni_" in e.get("name", ""):
                end.remove(e)
        for e in list(root.find("contact")):
            if "omni_" in str(e.attrib):
                root.find("contact").remove(e)
        if c["link7_total_mass_kg"] is not None:
            end.find("inertial").set("mass", str(c["link7_total_mass_kg"]))
            end.find("inertial").set("pos", numbers(arr(c["link7_com_m"], 3)))
        if c["mount_center_in_link7_m"] is not None:
            r = R.from_euler("xyz", arr(c["mount_xyz_deg"], 3), degrees=True)
            ET.SubElement(
                end,
                "geom",
                name="panel",
                type="box",
                pos=numbers(arr(c["mount_center_in_link7_m"], 3)),
                size=numbers(arr(c["mount_half_size_m"], 3)),
                quat=numbers(np.roll(r.as_quat(), 1)),
                rgba=".1 .6 .8 .5",
                margin=".008",
            )
        for i, box in enumerate(c["obstacles_world_xyz_halfsize"]):
            v = arr(box, 6)
            ET.SubElement(
                root.find("worldbody"),
                "geom",
                name="obstacle" + str(i),
                type="box",
                pos=numbers(v[:3]),
                size=numbers(v[3:]),
                margin=".01",
            )
        self.m = mj.MjModel.from_xml_string(
            ET.tostring(root, encoding="unicode"), assets=assets
        )
        self.d = mj.MjData(self.m)
        if [self.m.joint(i).name for i in range(self.m.njnt)] != [
            "openarm_right_joint" + str(i) for i in range(1, 8)
        ]:
            raise ValueError("七轴映射不一致")
        self.lo, self.hi = self.m.jnt_range.T
        mj.mj_forward(self.m, self.d)
        self.world = self.pose(0)
        self.limits = np.array([20, 20, 9, 9, 3, 3, 3])

    def pose(self, n):
        b = self.d.body("openarm_right_link" + str(n))
        return T(b.xmat.reshape(3, 3), b.xpos)

    def fk(self, q):
        self.d.qpos[:] = arr(q, 7)
        mj.mj_forward(self.m, self.d)
        return inv(self.world) @ self.pose(7)

    def check(self, q):
        if np.any(q < self.lo + 0.025) or np.any(q > self.hi - 0.025):
            raise ValueError("关节限位")
        pose = self.fk(q)
        for contact in self.d.contact:
            a, b = contact.geom
            if contact.dist < 0.006 and not all(
                self.m.geom_bodyid[k] in (0, 1) for k in (a, b)
            ):
                raise ValueError(
                    "碰撞风险 " + str((self.m.geom(a).name, self.m.geom(b).name))
                )
        if np.any(abs(self.d.qfrc_bias) > 0.85 * self.limits):
            raise ValueError("静态负载余量不足")
        return pose

    def path(self, q, target):
        q, target = arr(q, 7), arr(target, 7)
        delta = np.max(abs(target - q))
        if delta > 0.65:
            raise ValueError("单段幅度过大")
        for v in np.linspace(q, target, max(3, int(np.ceil(delta / 0.01)) + 1)):
            self.check(v)
        return max(2.0, 1.875 * delta / 0.12, np.sqrt(6 * delta / 0.18))

    def ik(self, goal, q):
        def fun(x):
            return np.r_[
                vec(inv(goal) @ self.fk(x)) * [1, 1, 1, 5, 5, 5], 0.01 * (x - q)
            ]

        a = least_squares(fun, q, bounds=(self.lo + 0.03, self.hi - 0.03), max_nfev=60)
        if np.linalg.norm(fun(a.x)[:6]) > 0.025:
            raise ValueError("IK不可达")
        return a.x


def ref(a, b, u, duration):
    t = np.clip(u / duration, 0.0, 1.0)
    return (
        a + (b - a) * t**3 * (10 - 15 * t + 6 * t * t),
        (b - a) * 30 * t * t * (1 - t) ** 2 / duration,
    )


def coarse(arm, q):
    # Compact wrist excursions from a verified, visible centre.
    out = []
    for j, d in [
        (5, 0.18),
        (5, -0.18),
        (6, 0.2),
        (6, -0.2),
        (4, 0.23),
        (4, -0.23),
        (3, 0.12),
        (3, -0.12),
    ]:
        x = q.copy()
        x[j] += d
        try:
            arm.path(out[-1] if out else q, x)
        except ValueError:
            continue
        out.append(x)
    if len(out) < 6:
        raise ValueError("粗标定可行姿态不足，请重新选择中心姿态")
    return out


def fine(arm, q, board, X, Y, size, n=40):
    # Generate feasible camera-frame targets about the visible board centre.
    N = inv(X) @ arm.fk(q) @ Y
    center = np.r_[board.wh / 2, 0.0]
    origin = transform(N, center)
    rng = np.random.default_rng(33)
    out = []
    cur = q
    for i in range(12 * n):
        grid = [
            (0, 0),
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
            (-1, -1),
            (1, 1),
            (-1, 1),
            (1, -1),
        ]
        x, y = grid[i % 9]
        offset = np.array(
            [x * 0.065, y * 0.042, rng.uniform(-0.06, 0.06)]
        ) * rng.uniform(0.5, 1.2)
        rot = (
            N[:3, :3]
            @ R.from_euler(
                "xyz", rng.uniform(-1, 1, 3) * [23, 23, 30], degrees=True
            ).as_matrix()
        )
        target = T(rot, origin + offset - rot @ center)
        if min(transform(target, board.outer)[:, 2]) < 0.22:
            continue
        uv = board.project(target, board.outer)
        if np.any(uv < 22) or np.any(uv > np.asarray(size) - 22):
            continue
        try:
            new = arm.ik(X @ target @ inv(Y), cur)
            arm.path(cur, new)
        except ValueError:
            continue
        if any(np.linalg.norm(old - new) < 0.11 for old in out):
            continue
        cur = new
        out.append(cur)
        if len(out) == n:
            return out
    raise ValueError(f"仅找到{len(out)}/{n}个可行姿态，检查视野、障碍物或起始位置")
