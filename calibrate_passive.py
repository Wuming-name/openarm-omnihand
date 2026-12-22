"""Fixed D435, hand-positioned disabled OpenArm. Capture, hold out and solve."""
import argparse
from collections import deque
from pathlib import Path
import time

import cv2 as cv
import numpy as np

from calibration.arm import Arm
from calibration.camera import Camera
from calibration.core import gap, load, save
from calibration.drive import Reader
from calibration.session import session, replay
from teach_openarm import reduce_window


def read_disabled(reader):
    if reader.bus.allow_control or reader.bus.config["arm_channel"] != "can1":
        raise RuntimeError("Requires read-only can1")
    state = reader.state()
    if len(reader.bus.states) != 7 or any(s["status"] != 0 for s in reader.bus.states.values()):
        raise RuntimeError("Expected seven disabled joints")
    if not np.isfinite(np.hstack(state)).all():
        raise ValueError("Nonfinite state")
    return state


def distinct(previous, M, N):
    for old_m, old_n in previous:
        for a, b in ((old_m, M), (old_n, N)):
            mm, deg = gap(a, b)
            if mm < 25 and deg < 7:
                return False
    return True


def acquire(out, cam, reader, arm, previous, target):
    title = "D435 | disabled arm | auto capture"
    cv.namedWindow(title, cv.WINDOW_NORMAL)
    cv.resizeWindow(title, 1120, 630)
    rows = deque(maxlen=32)
    paused = False
    while len(previous) < target:
        image, depth, stamp = cam.read()
        q, v, tau, ts = read_disabled(reader)
        stamp.update(q=q, v=v, tau=tau, feedback_host=ts)
        show = image.copy()
        label = "PAUSED" if paused else "Show board | need 18+ corners, RMS <= 1px"
        if not paused:
            try:
                obs = cam.board.detect(image)
            except ValueError:
                rows.clear()
            else:
                for p in obs["uv"]:
                    cv.circle(show, tuple(np.int32(p)), 4, (0, 240, 40), -1)
                rows.append((image, depth, stamp, obs))
                label = f"{len(obs['ids'])}/24 RMS {obs['rms']:.2f}px | "
                try:
                    idx, data = reduce_window(rows, cam.board)
                except ValueError as e:
                    label += str(e) if str(e).isascii() else "Hold steady"
                else:
                    M = arm.fk(data["q"])
                    if not distinct(previous, M, data["N"]):
                        label += "Similar pose: change tilt or position"
                    else:
                        n = len(previous)+1
                        split = "test" if n % 5 == 0 else "fit"
                        folder = out / str(time.time_ns())
                        folder.mkdir()
                        rgb, z, frame, _ = rows[idx]
                        for name, im in [("color.png", rgb), ("depth_raw.png", z)]:
                            if not cv.imwrite(str(folder / name), im):
                                raise IOError(name)
                        data.update(split=split, frame=frame, options=cam.options(), B_T_G=M)
                        save(folder / "sample.json", data)
                        previous.append((M.copy(), data["N"].copy()))
                        rows.clear()
                        label += "SAVED"
                        print(f"已保存 {n}/{target} {split} RMS={data['rms']:.3f}px", flush=True)
        for i, line in enumerate([f"{len(previous)}/{target} | P pause/resume | Q finish", label]):
            cv.putText(show, line, (10, 32+32*i), cv.FONT_HERSHEY_SIMPLEX, .72, (0, 205, 255), 2)
        cv.imshow(title, show)
        key = cv.waitKey(1) & 255
        if key in (27, 113, 81) or cv.getWindowProperty(title, cv.WND_PROP_VISIBLE) < 1:
            break
        if key in (80, 112):
            paused = not paused
            rows.clear()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=Path("runs/passive01"))
    p.add_argument("--target", type=int, default=20)
    a = p.parse_args()
    out = a.out
    c = load("runs/site.json")
    if c["serial"] != "944122072253" or c["board_mm"] != [210, 150]:
        p.error("Unexpected D435 serial or board dimensions")
    if load("runs/hardware.json")["arm_channel"] != "can1" or a.target < 10:
        p.error("Expected can1 and target >= 10")
    c = dict(c, acquisition="passive_v1", live_reviewed=False)
    arm = Arm(c)
    previous = []
    samples = sorted(out.glob("*/sample.json"))
    if out.exists() and not (out/"session.json").exists():
        p.error("Use a fresh output directory")
    if out.exists():
        rec = load(out/"session.json")
        if rec["config"] != c or rec.get("synthetic"):
            p.error("Incompatible session; choose a new --out")
        session(out, c, rec["camera"])
        for path in samples:
            data = load(path)
            previous.append((arm.fk(data["q"]).copy(), np.array(data["N"])))
    if len(previous) < a.target:
        reader = Reader("runs/hardware.json", read_only_probe=True)
        cam = None
        try:
            read_disabled(reader)
            cam = Camera(c)
            session(out, c, cam.meta)
            acquire(out, cam, reader, arm, previous, a.target)
        finally:
            reader.close()
            if cam is not None:
                cam.pipe.stop()
            cv.destroyAllWindows()
    if len(previous) >= 10:
        replay(out)
        print("结果", out/"result.json", out/"validation.csv")
    else:
        print("已保留样本，重新运行原命令续采。")


if __name__ == "__main__":
    main()
