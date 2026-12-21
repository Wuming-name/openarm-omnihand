import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
import numpy as np
import cv2 as cv
from .core import Board, load, solve, T, inv
from .arm import review, ref
from .session import session


class Tests(unittest.TestCase):
    def setUp(self):
        self.c = load("calibration/config.json")
        self.cam = dict(K=[[900, 0, 640], [0, 900, 360], [0, 0, 1]], D=[0] * 5)
        self.board = Board(self.c, self.cam)

    def test_board(self):
        ar = cv.aruco
        board = ar.CharucoBoard(
            (7, 5), 0.03, 0.022, ar.getPredefinedDictionary(ar.DICT_5X5_100)
        )
        image = np.full((720, 1280), 255, np.uint8)
        image[60:660, 220:1060] = board.generateImage((840, 600))
        o = self.board.detect(image)
        self.assertEqual(len(o["ids"]), 24)
        self.assertAlmostEqual(o["N"][2, 3], 0.20265 * 900 / 840, delta=0.001)
        self.assertLess(o["rms"], 0.2)
        with self.assertRaises(ValueError):
            self.board.detect(np.zeros_like(image))

    def test_degenerate(self):
        rows = [dict(M=np.eye(4), N=np.eye(4), split="fit")] * 6
        with self.assertRaises(ValueError):
            solve(self.board, rows, np.eye(4))

    def test_motion_locked(self):
        with self.assertRaises(ValueError):
            review(self.c)

    def test_profiles(self):
        with TemporaryDirectory() as p:
            meta = dict(
                serial="A",
                depth={},
                rgb=self.cam,
                scale=0.001,
                C_T_D=np.eye(4).tolist(),
            )
            session(Path(p), self.c, meta)
            with self.assertRaises(ValueError):
                session(Path(p), self.c, dict(meta, serial="B"))

    def test_ref(self):
        a, b = np.zeros(7), np.ones(7) * 0.2
        for u, goal in [(0, a), (4, b)]:
            q, v = ref(a, b, u, 4)
            np.testing.assert_allclose(q, goal)
            np.testing.assert_allclose(v, 0)

    def test_transforms(self):
        p = T(np.eye(3), [0, 0.1, 0.3])
        np.testing.assert_allclose(p @ inv(p), np.eye(4))

    def test_depth_plane(self):
        from .report import depth_plane

        meta = dict(
            depth=dict(
                model="distortion.none",
                D=[0] * 5,
                K=[[100, 0, 30], [0, 100, 30], [0, 0, 1]],
            ),
            scale=0.001,
            C_T_D=np.eye(4),
        )
        z = np.full((60, 60), 500, np.uint16)
        self.assertAlmostEqual(
            depth_plane(
                z, meta, T(np.eye(3), [-0.1, -0.075, 0.498]), np.array([0.2, 0.15])
            ),
            2,
        )

    def test_feedback_lock(self):
        from .drive import measured
        import time
        from types import SimpleNamespace

        s = dict(
            q=0.0,
            velocity=0.0,
            torque=0.0,
            mos_c=30,
            rotor_c=31,
            status=0,
            received_monotonic=time.monotonic(),
        )
        bus = SimpleNamespace(
            config=dict(
                motors=[dict(tx=i) for i in range(7)],
                feedback_timeout_s=0.05,
                max_temperature_c=70,
            ),
            drain=lambda: None,
            states={i: s for i in range(7)},
        )
        with self.assertRaises(RuntimeError):
            measured(bus, True)
        s.update(status=1, received_monotonic=0)
        with self.assertRaises(RuntimeError):
            measured(bus, True)
