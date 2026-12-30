import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import glfw
import numpy as np
import torch

from experiments.home import check_walk, toggle
from pai_lab.integrated import Integrated
from pai_lab.manipulation import BASE
from pai_lab.scenes import Room
from pai_lab.sensors import Monitor

# Synthetic fixture only. No apartment data required.
SCENE = """<mujoco><compiler angle="radian"/><worldbody>
<geom type="plane" size="4 4 .1"/>
<body pos="3 3 1"><joint name="hinge" damping="2"/>
<geom type="box" size=".1 .2 .4"/></body></worldbody>
<actuator><position name="door1" joint="hinge" kp="5" ctrlrange="0 1"/></actuator>
</mujoco>"""


class HomeTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "test.xml"
        self.path.write_text(SCENE)

    def test_optional_package(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        provider=SimpleNamespace(scene_path=Mock(return_value=self.path))
        with patch.dict("os.environ", {"PAI_HOME_XML":""}), patch.dict("sys.modules", {"pai_homelab":provider}):
            self.path.with_suffix(".json").write_text('{"spawn":[0,0,0]}')
            self.assertEqual(Room.load().path, self.path.resolve())
            provider.scene_path.assert_called_once_with()
            provider.scene_path.reset_mock()
            Room.load(self.path)
            with patch.dict("os.environ", {"PAI_HOME_XML":str(self.path)}):
                Room.load()
            provider.scene_path.assert_not_called()

    def test_missing_optional_package(self):
        with patch.dict("os.environ", {"PAI_HOME_XML":""}), patch.dict("sys.modules", {"pai_homelab":None}):
            with self.assertRaisesRegex(FileNotFoundError,"No Home environment"):
                Room.load()
            self.assertEqual(Room.load(self.path,[0,0,0]).path,self.path.resolve())

    def test_resolution(self):
        with patch.dict("os.environ", {"PAI_HOME_XML": str(self.path)}):
            with self.assertRaises(ValueError):
                Room.load()
            self.path.with_suffix(".json").write_text('{"spawn":[1,2,90]}')
            self.assertEqual(Room.load().spawn, (1, 2, 90))
            self.assertEqual(Room.load(spawn=[0, 0, 0]).spawn, (0, 0, 0))
            with self.assertRaises(ValueError):
                Room.load(spawn=[0, 0, float("nan")])
            with self.assertRaises(FileNotFoundError):
                Room.load(self.path.parent / "missing.xml")

    @unittest.skipUnless(BASE.exists(), "Install JZ first")
    def test_walk_and_isolation(self):
        torch.set_num_threads(1)
        r = Integrated(Room.load(self.path, [0, 0, 90]))
        self.assertEqual(r.model.nu, 44)
        self.assertEqual(r.model.ncam, 4)
        self.assertEqual(r.model.body("world").geomnum, 1)
        self.assertFalse(any("Bottle" in line for line in Monitor(r.model).lines(r.data)))
        toggle(r, glfw.KEY_Z)
        r.step()
        self.assertEqual(r.data.ctrl[-1], 1)
        toggle(r, glfw.KEY_Z)
        self.assertEqual(r.data.ctrl[-1], 0)
        check_walk(r)
        r.reset()
        np.testing.assert_allclose(r.data.qpos[:2], [0, 0])
        self.assertFalse(np.any(r.data.ctrl))
