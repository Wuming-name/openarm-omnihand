import argparse
from pathlib import Path
import numpy as np
from .core import load, save, T, inv, R, Board, gap
from .arm import Arm, coarse
from .session import plan, preview, replay, collect


def demo(c, out):
    out.mkdir(parents=True, exist_ok=False)
    c = dict(c, board_mm=[210, 150])
    a = Arm(c)
    cam = dict(
        rgb=dict(
            K=[[920, 0, 640], [0, 915, 360], [0, 0, 1]],
            D=[0] * 5,
            width=1280,
            height=720,
        )
    )
    board = Board(c, cam["rgb"])
    q = np.array([0.1, 0.4, 0.1, 1.0, 0.1, 0.1, 0.1])
    print("可行粗姿态", len(coarse(a, q)))
    Y = T(R.from_euler("xyz", [0.2, -0.15, 0.3]).as_matrix(), [-0.105, -0.075, 0.09])
    X = a.fk(q) @ Y @ inv(T(np.eye(3), [-0.105, -0.075, 0.58]))
    save(out / "session.json", dict(config=c, camera=cam, synthetic=True))
    rng = np.random.default_rng(32)
    i = 0
    for _ in range(600):
        v = q + rng.uniform(-1, 1, 7) * [0.12, 0.16, 0.13, 0.13, 0.28, 0.32, 0.31]
        try:
            M = a.check(v)
        except ValueError:
            continue
        N = inv(X) @ M @ Y
        uv = board.project(N, board.points)
        if np.any(uv < 20) or np.any(uv > [1260, 700]):
            continue
        folder = out / f"{i:02}"
        folder.mkdir()
        save(
            folder / "sample.json",
            dict(
                q=v,
                ids=np.arange(24),
                uv=uv + rng.normal(0, 0.12, uv.shape),
                split="fit" if i < 30 else "test",
            ),
        )
        i += 1
        if i == 40:
            break
    if i != 40:
        raise RuntimeError("测试姿态不足")
    r = replay(out)
    error = gap(X, r["B_T_C"])
    print("Synthetic truth error (mm, deg)", error)
    if np.any(error > [1, 0.1]):
        raise RuntimeError("仿真回归测试失败")


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "mode",
        choices=[
            "demo",
            "camera",
            "probe",
            "manual",
            "coarse",
            "fine",
            "preview",
            "execute",
            "solve",
        ],
    )
    p.add_argument("--config", default="calibration/config.json")
    p.add_argument("--hardware", default="real_robot/config/hardware.json")
    p.add_argument("--out", type=Path, default=Path("runs/demo"))
    p.add_argument("--source", type=Path, default=Path("runs/coarse"))
    p.add_argument("--plan", type=Path, default=Path("runs/plan.json"))
    p.add_argument("--execute", action="store_true")
    args = p.parse_args()
    c = load(args.config)
    if args.mode == "demo":
        demo(c, args.out)
    elif args.mode == "probe":
        from .drive import Reader

        r = Reader(args.hardware)
        try:
            print("q rad, dq rad/s, torque Nm, monotonic", r.state())
        finally:
            r.close()
    elif args.mode in ("fine", "coarse"):
        args.plan.parent.mkdir(parents=True, exist_ok=True)
        plan(c, args.mode, args.source, args.plan)
    elif args.mode == "preview":
        preview(load(args.plan))
    elif args.mode == "solve":
        replay(args.out)
    else:
        if args.mode != "camera" and args.out == Path("runs/demo"):
            p.error("请提供独立 --out 目录")
        collect(args, c)


if __name__ == "__main__":
    main()
