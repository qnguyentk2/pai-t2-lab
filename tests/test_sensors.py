import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from pai_lab.camera import setup
from pai_lab.sensors import Monitor, contact_loads


class TestSensors(unittest.TestCase):
    def test_walking_telemetry(self):
        m, d, _ = setup()
        monitor = Monitor(m)
        self.assertEqual(len(monitor.joints), 31)
        mj.mj_step(m, d, nstep=150)
        before = d.qpos.copy()
        self.assertTrue(any("Gyro" in x for x in monitor.lines(d)))
        self.assertTrue(any("world" in pair for pair in contact_loads(m, d)))
        np.testing.assert_array_equal(before, d.qpos)
        mj.mj_step(m, d, nstep=20)
        monitor.lines(d)
        self.assertTrue(np.isfinite(monitor.accel).all())
        mj.mj_resetData(m, d)
        monitor.lines(d)
        self.assertIsNone(monitor.accel)

    def test_cli_dispatch(self):
        from pai_lab.__main__ import main

        for flags, experiment in [([], "walk"), (["--gripper"], "manipulation")]:
            with (
                patch("sys.argv", ["pai_lab", "sensors", *flags]),
                patch(f"experiments.{experiment}.main") as entry,
            ):
                main()
                entry.assert_called_once_with(sensors=True)
