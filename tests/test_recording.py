import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import torch

from pai_lab.integrated import Integrated
from pai_lab.manipulation import BASE
from pai_lab.recording import path_for, playback, record, save_snapshot
from pai_lab.scenes import Room
from tests.test_home import SCENE


class RunNames(unittest.TestCase):
    def test_local_only(self):
        for name in ("", "../x", "A/B", "C:\\example", "."):
            with self.assertRaises(ValueError):
                path_for(name)


@unittest.skipUnless(BASE.exists(), "Install JZ first")
class RunTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        directory = TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.scene = Path(directory.name) / "scene.xml"
        cls.scene.write_text(SCENE)
        cls.robot = Integrated(Room.load(cls.scene, [0, 0, 90]))

    def setUp(self):
        self.robot.reset()
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.enterContext(patch("pai_lab.recording.RUNS", Path(directory.name)))

    def test_continue_turning_with_room_and_hand(self):
        r = self.robot
        with record(r, "walk"):
            r.head[:] = [0.1, -0.1]
            r.grip, r.reach, r.lift = 0.06, 0.03, 0.01
            r.data.actuator("door1").ctrl[0] = 0.43
            for _ in range(105):
                r.step(0.3, 0.12)
            save_snapshot(r, "point")
            for _ in range(25):
                r.step(0.35, 0.1)
        before = r.data.qpos.copy(), r.data.qvel.copy(), r.data.ctrl.copy()
        for name, index in [("walk", 105), ("point", 0)]:
            r.reset()
            with playback(r, name) as run:
                run.seek(index)
                self.assertEqual(r.data.actuator("door1").ctrl[0], 0.43)
                np.testing.assert_array_equal(r.head, [0.1, -0.1])
                self.assertEqual(run.last, 130 if name == "walk" else 0)
            for _ in range(25):
                r.step(0.35, 0.1)
            for a, b in zip(before, (r.data.qpos, r.data.qvel, r.data.ctrl), strict=True):
                np.testing.assert_allclose(a, b, rtol=0, atol=1e-10)

    def test_seek_no_inference_or_overwrite(self):
        r = self.robot
        with record(r, "a"):
            r.step()
            sensors = r.data.sensordata.copy()
            r.step()
        with self.assertRaises(FileExistsError), record(r, "a"):
            pass
        with playback(r, "a") as run:
            with patch.object(r.policy.controller, "policy_step", side_effect=AssertionError):
                run.seek(1)
                np.testing.assert_array_equal(sensors, r.data.sensordata)
                run.seek(0)
                self.assertIsNone(r.policy.controller.policy.obs_history)
                self.assertEqual(r.data.time, 0)
                for i in [-1, 3]:
                    with self.assertRaises(ValueError):
                        run.seek(i)

    def test_interrupted_and_compatibility(self):
        r = self.robot
        with self.assertRaises(KeyboardInterrupt), record(r, "stopped"):
            r.step()
            raise KeyboardInterrupt
        self.assertIsNone(r.recorder)
        with playback(r, "stopped") as run:
            self.assertEqual(run.result, "interrupted")
            run.seek(1)
        with (
            patch.object(r, "room", None),
            self.assertRaisesRegex(ValueError, "mismatch"),
            playback(r, "stopped"),
        ):
            pass
