"""Independent pixel overlay and raw depth plane consistency."""

import csv
import numpy as np
import cv2 as cv
from .core import inv, transform, save


def depth_plane(z, meta, N, wh):
    # Project measured depth samples into board coordinates; no RGB pixel indexing into depth.
    d = meta["depth"]
    if any(d["D"]) and d["model"] != "distortion.brown_conrady":
        return None
    v, u = np.nonzero(z)
    if not len(u):
        return None
    K = np.asarray(d["K"], float)
    xy = cv.undistortPoints(
        np.stack([u, v], axis=-1).reshape(-1, 1, 2).astype(float),
        K,
        np.asarray(d["D"], float),
    ).reshape(-1, 2)
    xyz = np.c_[xy, np.ones(len(u))] * (z[v, u] * meta["scale"])[:, None]
    A = transform(inv(N) @ np.array(meta["C_T_D"]), xyz)
    inside = A[(A[:, :2] > 0.01).all(1) & (A[:, :2] < wh - 0.01).all(1)]
    if len(inside) < 40:
        return None
    return float(np.median(abs(inside[:, 2])) * 1000)


def export(path, res, board, rows, meta):
    with (path / "validation.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "id",
                "split",
                "mm",
                "deg",
                "projection_px",
                "pnp_px",
                "depth_plane_abs_median_mm",
            ]
        )
        i = {"test": 0, "fit": 0}
        for name, s in zip(res["samples"], rows):
            group = s["split"]
            err = res[group]["per_pose"][i[group]]
            i[group] += 1
            p = path / name
            dep = None
            if (p / "color.png").is_file():
                im = cv.imread(str(p / "color.png"))
                N = res["C_T_B"] @ s["M"] @ res["G_T_A"]
                pred = board.project(N, board.points[s["ids"]])
                for x, y in zip(s["uv"].astype(int), pred.astype(int)):
                    cv.line(im, tuple(x), tuple(y), (0, 255, 255), 1)
                    cv.circle(im, tuple(x), 5, (0, 255, 0), 1)
                    cv.circle(im, tuple(y), 2, (0, 0, 255), -1)
                cv.imwrite(str(p / "projection.png"), im)
                z = cv.imread(str(p / "depth_raw.png"), -1)
                if z is not None:
                    dep = depth_plane(z, meta, s["N"], board.wh)
            w.writerow([name, group, *err, s["rms"], dep])
