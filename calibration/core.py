"""Column vectors, metres, ^parent T_child; OpenCV optical axes."""

import json
from pathlib import Path
import numpy as np
import cv2 as cv
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def save(path, obj):
    p = Path(path)
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(
        json.dumps(
            obj,
            ensure_ascii=False,
            indent=2,
            allow_nan=False,
            default=lambda v: np.asarray(v).tolist(),
        ),
        encoding="utf8",
    )
    tmp.replace(p)


def T(r, t):
    a = np.eye(4)
    a[:3, :3] = r
    a[:3, 3] = np.ravel(t)
    return a


def inv(a):
    r = a[:3, :3].T
    return T(r, -r @ a[:3, 3])


def vec(a):
    return np.r_[R.from_matrix(a[:3, :3]).as_rotvec(), a[:3, 3]]


def mat(x):
    return T(R.from_rotvec(x[:3]).as_matrix(), x[3:6])


def gap(a, b):
    d = vec(inv(a) @ b)
    return np.array([1000 * np.linalg.norm(d[3:]), np.degrees(np.linalg.norm(d[:3]))])


def transform(a, p):
    return p @ a[:3, :3].T + a[:3, 3]


class Board:
    def __init__(self, cfg, cam):
        self.wh = np.array(cfg["board_mm"], float) / 1000
        if self.wh.shape != (2,) or not np.all((self.wh > 0.09) & (self.wh < 0.27)):
            raise ValueError("核对棋盘宽高，单位 mm")
        self.K = np.asarray(cam["K"], float)
        self.D = np.asarray(cam["D"], float)
        ar = cv.aruco
        b = ar.CharucoBoard(
            (7, 5), 0.03, 0.022, ar.getPredefinedDictionary(ar.DICT_5X5_100)
        )
        self.det = ar.CharucoDetector(b)
        self.points = (
            b.getChessboardCorners().reshape(-1, 3).astype(float)
            * np.r_[self.wh / [0.21, 0.15], 1.0]
        )
        self.outer = (
            np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]) * np.r_[self.wh, 1.0]
        )

    def project(self, N, points):
        return cv.projectPoints(
            np.ascontiguousarray(points, dtype=float),
            cv.Rodrigues(N[:3, :3])[0],
            N[:3, 3],
            self.K,
            self.D,
        )[0].reshape(-1, 2)

    def estimate(self, ids, uv):
        ids = np.asarray(ids, int).ravel()
        uv = np.asarray(uv, float).reshape(-1, 2)
        if (
            len(set(ids)) < 18
            or ids.min() < 0
            or ids.max() > 23
            or not np.isfinite(uv).all()
        ):
            raise ValueError("角点不足或无效")
        p = self.points[ids]
        ok, r, t = cv.solvePnP(p, uv, self.K, self.D)
        if not ok:
            raise ValueError("PnP failed")
        N = T(cv.Rodrigues(r)[0], t)
        err = np.sqrt(np.mean(np.sum((self.project(N, p) - uv) ** 2, axis=1)))
        if (
            not np.isfinite(N).all()
            or min(transform(N, self.outer)[:, 2]) <= 0
            or err > 1
        ):
            raise ValueError("PnP异常或重投影误差超过1px")
        return dict(ids=ids, uv=uv, N=N, rms=err)

    def detect(self, image):
        pts, ids, _, _ = self.det.detectBoard(image)
        if ids is None or len(ids) < 18:
            raise ValueError("未检测到足够角点")
        return self.estimate(ids, pts)


def stats(x):
    return dict(
        mean=np.mean(x, axis=0),
        p95=np.percentile(x, 95, axis=0),
        maximum=np.max(x, axis=0),
    )


def solve(board, rows, world):
    train = [s for s in rows if s["split"] == "fit"]
    test = [s for s in rows if s["split"] == "test"]
    if len(train) < 6:
        raise ValueError("至少需要6组求解姿态")
    M = np.array([s["M"] for s in train])
    N = np.array([s["N"] for s in train])
    sv = np.linalg.svd([vec(inv(M[0]) @ m)[:3] for m in M], compute_uv=False)
    if sv[1] < 0.14:
        raise ValueError("姿态退化，请增加绕另一根轴的旋转")
    G = np.array([inv(m) for m in M])

    def residual(x, items=train):
        C = inv(mat(x))
        Y = mat(x[6:])
        return np.concatenate(
            [
                (
                    board.project(C @ s["M"] @ Y, board.points[s["ids"]]) - s["uv"]
                ).ravel()
                for s in items
            ]
        )

    seeds = {}
    # Independent AX=XB seed; also works on builds without calibrateHandEye.
    from itertools import combinations

    pairs = [(M[i] @ G[j], N[i] @ inv(N[j])) for i, j in combinations(range(len(M)), 2)]
    u, _, vt = np.linalg.svd(sum(np.outer(vec(a)[:3], vec(b)[:3]) for a, b in pairs))
    rot = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    xyz = np.linalg.lstsq(
        np.vstack([a[:3, :3] - np.eye(3) for a, b in pairs]),
        np.hstack([rot @ b[:3, 3] - a[:3, 3] for a, b in pairs]),
        rcond=None,
    )[0]
    X = T(rot, xyz)
    ys = G @ X @ N
    Y = T(
        R.from_matrix(ys[:, :3, :3]).mean().as_matrix(), np.median(ys[:, :3, 3], axis=0)
    )
    seed = np.r_[vec(X), vec(Y)]
    seeds["SVD"] = (float(np.median(np.abs(residual(seed)))), seed)
    for name in ["PARK", "HORAUD", "TSAI", "DANIILIDIS", "ANDREFF"]:
        if not hasattr(cv, "calibrateHandEye"):
            break
        try:
            r, t = cv.calibrateHandEye(
                list(G[:, :3, :3]),
                list(G[:, :3, 3]),
                list(N[:, :3, :3]),
                list(N[:, :3, 3]),
                method=getattr(cv, "CALIB_HAND_EYE_" + name),
            )
            if (
                not np.isfinite(r).all()
                or not np.isfinite(t).all()
                or np.linalg.det(r) < 0.99
            ):
                continue
            X = T(r, t)
            ys = G @ X @ N
            Y = T(
                R.from_matrix(ys[:, :3, :3]).mean().as_matrix(),
                np.median(ys[:, :3, 3], axis=0),
            )
            seed = np.r_[vec(X), vec(Y)]
            seeds[name] = (float(np.median(np.abs(residual(seed)))), seed)
        except (cv.error, ValueError, np.linalg.LinAlgError):
            continue
    if not seeds:
        raise ValueError("无法求解有效初值")
    best = min(seeds, key=lambda k: seeds[k][0])
    fit = least_squares(
        residual,
        seeds[best][1],
        loss="soft_l1",
        f_scale=1.0,
        x_scale="jac",
        max_nfev=160,
    )
    if not fit.success or np.linalg.matrix_rank(fit.jac) < 12:
        raise ValueError("优化未收敛或约束不足")
    X, Y = mat(fit.x), mat(fit.x[6:])

    def report(items):
        errors = []
        for s in items:
            if min(transform(inv(X) @ s["M"] @ Y, board.outer)[:, 2]) <= 0:
                raise ValueError("负深度解")
            e = np.r_[
                gap(X @ s["N"], s["M"] @ Y),
                np.sqrt(np.mean(residual(fit.x, [s]).reshape(-1, 2) ** 2) * 2),
            ]
            errors.append(e)
        return (
            dict(n=len(items), summary=stats(errors), per_pose=errors)
            if errors
            else None
        )

    return dict(
        B_T_C=X,
        C_T_B=inv(X),
        G_T_A=Y,
        W_T_C=world @ X,
        W_T_mujoco_camera=world @ X @ np.diag([1, -1, -1, 1]),
        quat_xyzw=R.from_matrix(X[:3, :3]).as_quat(),
        rpy_xyz_deg=R.from_matrix(X[:3, :3]).as_euler("xyz", degrees=True),
        columns=["mm", "degree", "pixel_rms"],
        seed=best,
        initial={
            k: dict(median_abs_px=v[0], B_T_C=mat(v[1])) for k, v in seeds.items()
        },
        fit=report(train),
        test=report(test),
        rotation_singular_values=sv,
    )
