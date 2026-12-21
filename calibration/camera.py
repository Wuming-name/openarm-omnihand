import time
import numpy as np
import cv2 as cv
from .core import Board, save, T


def intr(s):
    i = s.get_intrinsics()
    return dict(
        width=i.width,
        height=i.height,
        fps=s.fps(),
        format=str(s.format()),
        model=str(i.model),
        K=[[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]],
        D=list(i.coeffs),
    )


class Camera:
    def __init__(self, c):
        import pyrealsense2 as rs

        self.rs = rs
        self.pipe = rs.pipeline()
        config = rs.config()
        if c["serial"]:
            config.enable_device(str(c["serial"]))
        for kind, fmt, (w, h, f) in [
            (rs.stream.color, rs.format.bgr8, c["rgb"]),
            (rs.stream.depth, rs.format.z16, c["depth"]),
        ]:
            config.enable_stream(kind, w, h, fmt, f)
        profile = self.pipe.start(config)
        try:
            dev = profile.get_device()
            self.sensor = dev.first_color_sensor()
            opts = c["color_options"]
            for key in (
                "enable_auto_exposure",
                "enable_auto_white_balance",
                "exposure",
                "gain",
                "white_balance",
            ):
                if key in opts:
                    self.sensor.set_option(getattr(rs.option, key), float(opts[key]))
            for _ in range(20):
                self.pipe.wait_for_frames(2500)
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            e = depth.get_extrinsics_to(color)
            rgb = intr(color)
            self.meta = dict(
                rgb=rgb,
                depth=intr(depth),
                options=self.options(),
                serial=dev.get_info(rs.camera_info.serial_number),
                scale=dev.first_depth_sensor().get_depth_scale(),
                C_T_D=T(
                    np.reshape(e.rotation, (3, 3), order="F"), e.translation
                ).tolist(),
            )
            if rgb["model"] not in (
                "distortion.none",
                "distortion.brown_conrady",
            ) and any(rgb["D"]):
                raise ValueError("不支持直接交给OpenCV的畸变模型 " + rgb["model"])
            self.board = Board(c, rgb)
            print(self.meta, flush=True)
        except BaseException:
            self.pipe.stop()
            raise

    def options(self):
        return {
            n: self.sensor.get_option(getattr(self.rs.option, n))
            for n in (
                "exposure",
                "gain",
                "white_balance",
                "enable_auto_exposure",
                "enable_auto_white_balance",
            )
            if self.sensor.supports(getattr(self.rs.option, n))
        }

    def read(self):
        frames = self.pipe.wait_for_frames(1500)
        now = time.monotonic()
        a, z = frames.get_color_frame(), frames.get_depth_frame()
        if not a or not z:
            raise RuntimeError("RGB-D 丢帧")
        for frame, k in [(a, "rgb"), (z, "depth")]:
            if intr(frame.profile.as_video_stream_profile()) != self.meta[k]:
                raise RuntimeError("相机配置变化，请另开会话")
        return (
            np.asanyarray(a.get_data()).copy(),
            np.asanyarray(z.get_data()).copy(),
            dict(
                host=now,
                rgb_ms=a.get_timestamp(),
                depth_ms=z.get_timestamp(),
                rgb_frame=a.get_frame_number(),
                depth_frame=z.get_frame_number(),
                clock=str(a.get_frame_timestamp_domain()),
            ),
        )

    def capture(self, arm, state, folder, split):
        # Discard queued frames after motion. Require a stable, fresh burst.
        for _ in range(5):
            self.read()
        series = []
        for _ in range(15):
            im, z, stamp = self.read()
            q, v, t, when = state()
            if abs(stamp["host"] - when) > 0.05 or np.max(abs(v)) > 0.018:
                raise ValueError("反馈不同步或未静止")
            obs = self.board.detect(im)
            series.append(
                (obs, im, z, dict(**stamp, q=q, v=v, tau=t, feedback_host=when))
            )
        qs = np.stack([r[3]["q"] for r in series])
        if np.ptp(qs, axis=0).max() > 0.003:
            raise ValueError("关节漂移")
        ids = sorted(set.intersection(*(set(o["ids"]) for o, *_ in series)))
        pixels = np.array(
            [[dict(zip(o["ids"], o["uv"]))[i] for i in ids] for o, *_ in series]
        )
        if len(ids) < 18 or pixels.std(0).max() > 1:
            raise ValueError("角点覆盖不足或振动")
        uv = np.median(pixels, 0)
        obs = self.board.estimate(ids, uv)
        _, im, z, stamp = series[np.argmin(((pixels - uv) ** 2).mean((1, 2)))]
        q = np.median(qs, axis=0)
        folder.mkdir()
        for name, img in [("color", im), ("depth_raw", z)]:
            if not cv.imwrite(str(folder / (name + ".png")), img):
                raise IOError("PNG写入失败")
        sample = dict(
            **obs,
            q=q,
            M=arm.fk(q),
            split=split,
            frame=stamp,
            history=[s[3] for s in series],
            corners=pixels,
            options=self.options()
        )
        save(folder / "sample.json", sample)
        return sample
