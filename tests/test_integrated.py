import unittest

import numpy as np
import torch

from experiments.integrated import check
from pai_lab.integrated import Integrated
from pai_lab.manipulation import BASE


@unittest.skipUnless(BASE.exists(), "Install JZ with python -m tools.setup_gripper")
class TestIntegrated(unittest.TestCase):
    def test_free_base_replay(self):
        torch.set_num_threads(1)
        robot = Integrated()
        self.assertEqual((len(robot.q), robot.model.nu, robot.model.ncam), (31, 43, 4))
        self.assertEqual(len(set(robot.q)), 31)
        self.assertFalse(set(robot.q).intersection(robot.fq.flat))
        check(robot)
        end = robot.data.qpos.copy()
        check(robot)
        np.testing.assert_allclose(end, robot.data.qpos, atol=1e-6)

    def test_controls(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        import glfw

        from experiments.integrated import manual

        robot = SimpleNamespace(grip=0.0, lift=0.0, reach=0.0, head=np.zeros(2), step=Mock())
        manual(
            robot, {glfw.KEY_W, glfw.KEY_C, glfw.KEY_E, glfw.KEY_U, glfw.KEY_LEFT}.__contains__
        )
        robot.step.assert_called_with(0.5, 0.0)
        self.assertTrue(min(robot.grip, robot.lift, robot.reach, robot.head[0]) > 0)
        manual(robot, lambda key: False)
        robot.step.assert_called_with(0.0, 0.0)
        self.assertEqual(robot.grip, 0.02)
