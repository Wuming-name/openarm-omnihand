"""Offline, independent static MIT estimates on disabled feedback; no CAN access."""
import argparse
import hashlib
from pathlib import Path

import mujoco as mj
import numpy as np

from real_robot.mit_servo import NativeMITServo
from ..arm import Arm
from ..core import load, save
from . import __main__ as scene
from .audit import MASS


def evaluate(snapshot, hw, sim, panel):
    rows = np.asarray(snapshot["samples_q_dq_torque_time"], float)
    if (snapshot.get("read_only") is not True or rows.shape != (30, 22)
            or not np.isfinite(rows).all() or np.any(np.diff(rows[:, -1]) <= 0)):
        raise ValueError("Expected 30 finite, time-ordered preflight samples")
    target = np.median(rows[:, :7], axis=0)
    if not np.allclose(target, snapshot["q_rad"], atol=1e-8, rtol=0):
        raise ValueError("Snapshot median mismatch")
    if np.ptp(rows[:, :7], axis=0).max() > .005:
        raise ValueError("Position varied by more than 0.005 rad")
    body = sim.m.body("openarm_right_link7").id
    com = panel[:3, 3] + panel[:3, 2]*.005
    jac = np.zeros((3, 7))
    physics = dict(torque_limits=sim.limits.tolist(), vmax=[.14]*7, max_target_lead_rad=.015)
    gravity, estimates = [], []
    for row in rows:
        q, vel, tau = np.split(row[:21], 3)
        sim.check(q)
        point = sim.d.xpos[body] + sim.d.xmat[body].reshape(3, 3) @ com
        mj.mj_jac(sim.m, sim.d, jac, None, point, body)
        ff = sim.d.qfrc_bias + MASS*9.81*jac[2]
        if np.any(np.abs(ff) > .85*sim.limits):
            raise ValueError("Static gravity budget exceeded")
        # Samples are ~33 ms apart, not a 500 Hz stream. Evaluate each separately.
        motor = NativeMITServo(hw, physics, sim.lo+.02, sim.hi-.02)
        motor.accept(target, np.zeros(7), ff, q, 0.)
        motor.tick(q, vel, 0., tau)
        if motor.fault:
            raise RuntimeError(motor.fault)
        gravity.append(ff)
        estimates.append(motor.last_estimated_torque)
    speed = np.abs(rows[:, 7:14])
    return dict(offline_only=True, motion_authorized=False, timeout_raw=snapshot["timeout_raw"],
                assumed_panel_com_m=com, panel_kg=MASS, target_rad=target,
                peak_speed_rad_s=speed.max(axis=0),
                speed_rejections_per_joint=(speed > .02).sum(axis=0),
                speed_rejected_frames=int(np.any(speed > .02, axis=1).sum()),
                median_static_gravity_Nm=np.median(gravity, axis=0),
                peak_abs_estimated_Nm=np.abs(estimates).max(axis=0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--folder", type=Path, default=Path("runs/teach_20261222_193649"))
    args = parser.parse_args()
    d = load(args.folder/"reference.json")
    hw = load("runs/hardware.json")
    c = d["config"]
    if hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest() != d["model_sha256"]:
        raise ValueError("Model mismatch")
    if [m["joint"] for m in hw["motors"]] != [f"openarm_right_joint{i}" for i in range(1,8)]:
        raise ValueError("Joint order mismatch")
    scene.size = [210, 150]
    X, _, panel, _ = scene.pose(d, scene.size)
    scene.ArmWorld = Arm(c).world
    sim = scene.build(c, X, panel, d["camera"]["rgb"], guards=True,
                      split_base=True, height_mm=1000.)
    result = evaluate(load(args.snapshot), hw, sim, panel)
    for key, value in result.items():
        print(key, value)
    dest = args.snapshot.with_name("hold_review_" + args.snapshot.name)
    save(dest, result)
    print("Offline only. No CAN, timing or physical hold test.", dest)


if __name__ == "__main__":
    main()
