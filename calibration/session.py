import time
import hashlib
from pathlib import Path
import multiprocessing as mp
import numpy as np
import cv2 as cv
from .arm import Arm, review, coarse, fine, arr, ref
from .core import Board, load, save, solve, inv
from .camera import Camera
from .drive import Reader, servo


def session(path, c, meta):
    path.mkdir(parents=True, exist_ok=True)
    p = path / "session.json"
    data = dict(
        config=c,
        camera=meta,
        model_sha256=hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest(),
    )
    if p.exists():
        old = load(p)
        for k in ("serial", "rgb", "depth", "scale", "C_T_D"):
            if old["camera"][k] != meta[k]:
                raise ValueError("相机变化，请另建目录")
        if old["config"] != c or old["model_sha256"] != data["model_sha256"]:
            raise ValueError("配置变化，请另建目录")
    else:
        save(p, data)


def replay(path):
    data = load(path / "session.json")
    c = data["config"]
    arm = Arm(c)
    board = Board(c, data["camera"]["rgb"])
    rows = []
    for p in sorted(path.glob("*/sample.json")):
        s = load(p)
        rows.append(
            dict(
                **board.estimate(s["ids"], s["uv"]), M=arm.fk(s["q"]), split=s["split"]
            )
        )
    res = solve(board, rows, arm.world)
    res["samples"] = [str(p.parent.name) for p in sorted(path.glob("*/sample.json"))]
    res["camera"] = data["camera"]
    res["board_mm"] = c["board_mm"]
    res["model_sha256"] = hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest()
    res["synthetic"] = bool(data.get("synthetic"))
    from .report import export

    export(path, res, board, rows, data["camera"])
    save(path / "result.json", res)
    print(
        "B_T_C (m)",
        res["B_T_C"],
        "fit",
        res["fit"]["summary"],
        "test",
        res["test"] and res["test"]["summary"],
    )
    return res


def plan(c, stage, source, dest):
    arm = Arm(c)
    q = arr(c["start_q_rad"], 7)
    if stage == "coarse":
        qs = coarse(arm, q)
    else:
        data = load(source / "session.json")
        res = load(source / "result.json")
        if (
            res["synthetic"]
            or data["camera"]["serial"] != c["serial"]
            or res["board_mm"] != c["board_mm"]
        ):
            raise ValueError("相机、板或来源不匹配")
        if (
            res["model_sha256"]
            != hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest()
        ):
            raise ValueError("粗标定模型已改变")
        if np.any(np.asarray(res["fit"]["summary"]["mean"]) > [10, 2, 5]):
            raise ValueError("粗标定残差过大")
        rgb = data["camera"]["rgb"]
        qs = fine(
            arm,
            q,
            Board(c, rgb),
            np.array(res["B_T_C"]),
            np.array(res["G_T_A"]),
            [rgb["width"], rgb["height"]],
        )
    steps = []
    for i, t in enumerate(qs):
        steps.append(
            dict(target=t, duration=arm.path(q, t), split="test" if i >= 30 else "fit")
        )
        q = t
    save(
        dest,
        dict(
            config=c,
            stage=stage,
            steps=steps,
            model_sha256=hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest(),
            rgb=data["camera"]["rgb"] if stage == "fine" else None,
        ),
    )
    print(dest, len(steps), "poses")


def preview(plan):
    import mujoco.viewer as viewer

    c = plan["config"]
    arm = Arm(c)
    q = arr(c["start_q_rad"], 7)
    with viewer.launch_passive(arm.m, arm.d) as win:
        for step in plan["steps"]:
            t = np.array(step["target"])
            duration = arm.path(q, t)
            start = time.monotonic()
            while True:
                if not win.is_running():
                    return
                u = time.monotonic() - start
                with win.lock():
                    arm.check(ref(q, t, u, duration)[0])
                win.sync()
                if u >= duration:
                    break
                time.sleep(0.02)
            q = t


class Client:
    def __init__(self, c, hw, steps):
        ctx = mp.get_context("spawn")
        self.pipe, other = ctx.Pipe()
        self.proc = ctx.Process(
            target=servo, args=(other, c, hw, [s["target"] for s in steps])
        )
        self.proc.start()
        other.close()
        if not self.pipe.poll(45):
            raise TimeoutError("控制进程未就绪")
        self.last = self.pipe.recv()

    def state(self):
        self.pipe.send("poll")
        while self.pipe.poll():
            self.last = self.pipe.recv()
        if time.monotonic() - self.last[-1] > 0.05:
            raise RuntimeError("反馈过期")
        return self.last[2:]

    def close(self):
        if self.proc.is_alive():
            self.pipe.send("end")
            self.proc.join(2)


def frame(camera, label):
    im, _, _ = camera.read()
    try:
        o = camera.board.detect(im)
        for p in o["uv"]:
            cv.circle(im, tuple(np.int32(p)), 4, (0, 245, 30), -1)
        ok = True
        label += f" | {len(o['ids'])}/24  RMS {o['rms']:.2f}px"
    except ValueError:
        ok = False
        label += " | Check board"
    cv.putText(im, label, (10, 30), cv.FONT_HERSHEY_SIMPLEX, 0.62, (0, 190, 255), 2)
    cv.imshow("OpenArm calibration", im)
    return ok, cv.waitKey(1) & 255


def collect(args, c):
    live = args.mode == "execute"
    check = args.mode == "camera"
    if not check and c["dimensions_verified"] is not True:
        raise ValueError("请先测量棋盘并确认配置")
    if live:
        review(c)
        plan_data = load(args.plan)
        if c != plan_data["config"] or not args.execute:
            raise ValueError("请复核计划并传入 --execute")
        if (
            plan_data["model_sha256"]
            != hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest()
        ):
            raise ValueError("模型变化，请重新规划")
        steps = plan_data["steps"]
        if not steps:
            raise ValueError("空计划")
        if args.out.exists():
            raise ValueError("真机采集必须使用全新目录")
    arm = None if check else Arm(c)
    cam = Camera(c)
    reader = None
    try:
        if check:
            while frame(cam, "Preview | Q exit")[1] not in (27, 113):
                pass
            return
        session(args.out, c, cam.meta)
        if live:
            if plan_data["rgb"] and cam.meta["rgb"] != plan_data["rgb"]:
                raise ValueError("RGB 内参变化，请重新做粗标定")
            save(args.out / "plan.json", plan_data)
            if not frame(cam, "Check initial pose")[0]:
                raise ValueError("起点未检测到标定板")
            if input("已完成预演、机械支撑及急停检查，输入 ARM 启动保持: ") != "ARM":
                return
            reader = Client(c, args.hardware, steps)
        else:
            reader = Reader(args.hardware)
        count = 0
        stable = None
        pending = False
        aborted = False
        valid = False
        auto = False
        while True:
            q, v, _, _ = reader.state()
            done = live and count == len(steps)
            stopped = not live or reader.last[1]
            if stopped and max(abs(v)) < 0.018:
                if stable is None:
                    stable = time.monotonic()
            else:
                stable = None
            ready = stable is not None and time.monotonic() - stable > 0.6
            label = (
                "SUPPORT ARM then X to end"
                if done or aborted
                else (
                    "N step | A auto | P pause | SPACE stop"
                    if live
                    else "F fit | V validation | Q exit"
                )
            )
            valid, key = frame(cam, f"{count} | " + label)
            if cv.getWindowProperty("OpenArm calibration", cv.WND_PROP_VISIBLE) < 1:
                raise RuntimeError("预览已关闭")
            if live:
                if key in (27, 32, 113) and not aborted:
                    reader.pipe.send("stop")
                    aborted = True
                if done or aborted:
                    if key == 120 and stopped:
                        break
                    continue
                if key == 112:
                    auto = False
                if key == 97:
                    auto = True
                if pending and stopped and reader.last[0] == count + 1 and ready:
                    if not valid:
                        auto = False
                        continue
                    split = steps[count]["split"]
                elif not pending and ready and valid and (auto or key == 110):
                    reader.pipe.send("next")
                    pending = True
                    stable = None
                    continue
                else:
                    continue
            elif key in (27, 113):
                break
            elif key in (102, 118) and ready and valid:
                split = "fit" if key == 102 else "test"
            else:
                continue
            try:
                row = cam.capture(
                    arm, reader.state, args.out / str(time.time_ns()), split
                )
            except ValueError as e:
                print("拒绝样本", e)
                auto = False
                continue
            count += 1
            print(count, split, row["rms"], flush=True)
            pending = False
            stable = None
    except BaseException:
        if live and reader and reader.proc.is_alive():
            try:
                reader.pipe.send("stop")
                print(
                    "异常，尝试保持。先支撑机械臂，再在终端输入 END 退出。", flush=True
                )
                import select, sys

                while reader.proc.is_alive():
                    reader.state()
                    if (
                        select.select([sys.stdin], [], [], 0.04)[0]
                        and sys.stdin.readline().strip() == "END"
                    ):
                        break
            except (EOFError, OSError, RuntimeError):
                pass
        raise
    finally:
        if reader:
            reader.close()
        cam.pipe.stop()
        cv.destroyAllWindows()
