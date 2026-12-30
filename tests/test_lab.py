import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import mujoco as mj
import numpy as np
import torch

from experiments.walk import trial
from pai_lab.camera import depth_map, pose, setup
from pai_lab.integrity import verify_all
from pai_lab.locomotion import Locomotion
from tools.setup import stage


class LabTests(unittest.TestCase):
    def test_vendor(self):
        verify_all()

    def test_corruption(self):
        with TemporaryDirectory() as temp, self.assertRaises(ValueError):
            stage(Path(temp), {"files": {"sample.pt": "0" * 64}}, lambda _: b"invalid")

    def test_optics(self):
        m, d, _ = setup()
        self.assertEqual((m.nu, m.ncam), (31, 4))
        pose(d)
        mj.mj_forward(m, d)
        before = d.cam_xmat.copy()
        pose(d, 0.4, 0.1, 1.25)
        mj.mj_forward(m, d)
        for name in ("pov", "waist", "left", "right"):
            i = m.camera(name).id
            self.assertEqual(np.allclose(d.cam_xmat[i], before[i]), name == "waist")
        near = m.vis.map.znear * m.stat.extent
        far = m.vis.map.zfar * m.stat.extent
        _, depth = depth_map(np.array([[0.0, 1.0]]), m)
        np.testing.assert_allclose(depth, [[far, near]])

    def test_offline_replay(self):
        torch.set_num_threads(1)
        with patch("socket.socket.connect", side_effect=AssertionError("network access")):
            robot = Locomotion()
            with self.assertRaises(ValueError):
                robot.walk(2)
            results = []
            for _ in range(2):
                run = trial(robot)
                with self.assertRaises(StopIteration) as end:
                    while True:
                        next(run)
                metrics = end.exception.value
                self.assertGreater(metrics["min_z"], 0.8)
                self.assertAlmostEqual(metrics["walk_dx"], 1.9746, delta=0.1)
                self.assertLess(abs(metrics["after_zero_dx"]), 0.5)
                results.append(metrics)
            for k, v in results[0].items():
                self.assertAlmostEqual(v, results[1][k], places=5)
