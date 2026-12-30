"""Bench fixture: fixed torso, position servos and a free bottle."""

import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import ROOT
from .integrity import verify

ENTRY = json.loads((ROOT / "gripper.lock.json").read_text(encoding="utf8"))
BASE = ROOT / "vendor" / "booster_jz"
MODEL = BASE / "robots/T2/T2_31dof_JZgripper"

SIGNS = (1, -1, -1, 1, 1, -1)


def build():
    if not BASE.is_dir():
        raise FileNotFoundError("Run python -m tools.setup_gripper first.")
    verify(BASE, ENTRY)
    root = ET.parse(MODEL / "T2_31dof_JZgripper.xml").getroot()
    root.find("compiler").set("meshdir", (MODEL / "meshes").as_posix())
    root.find("option").attrib.update(integrator="implicitfast", cone="elliptic", impratio="50")
    world = root.find("worldbody")
    for name in ("actuator", "sensor"):
        root.remove(root.find(name))
    controls = ET.SubElement(root, "actuator")
    for body in world.iter("body"):
        body.set("gravcomp", "1")
        for j in body.findall("joint"):
            if j.get("type") == "free":
                body.remove(j)
                continue
            name = j.get("name")
            finger = name.startswith(("left_joint", "right_joint"))
            j.set("damping", "0.3" if finger else "18")
            j.set("armature", "0.001" if finger else "0.06")
            ET.SubElement(
                controls, "position", name=name, joint=name, kp="24" if finger else "900"
            )
        for g in body.findall("geom"):
            if g.get("class") == "collision":
                g.attrib.update(
                    contype="2",
                    conaffinity="1",
                    friction="1.6 .01 .001",
                    condim="4",
                    solref=".004 1",
                )
    add_table(world)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Bench:
    def __init__(self):
        self.m = build()
        self.d = mj.MjData(self.m)
        self.reset()

    def reset(self):
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        for key, value in [
            ("left_shoulder_roll_joint", -1.32),
            ("right_shoulder_roll_joint", 1.515),
            ("right_elbow_yaw_joint", 1.57),
        ]:
            d.joint(key).qpos[0] = value
            d.actuator(key).ctrl[0] = value
        self.grip = 0.0
        self.lift = 0.0
        mj.mj_forward(m, d)

    def step(self, close=0, up=0):
        self.grip = np.clip(self.grip + 0.01 * close, 0, 0.62)
        self.lift = np.clip(self.lift + 0.003 * up, -0.04, 0.32)
        for i, sign in enumerate(SIGNS, 1):
            self.d.actuator("right_joint" + str(i)).ctrl[0] = sign * self.grip
        self.d.actuator("right_elbow_yaw_joint").ctrl[0] = 1.57 + self.lift
        mj.mj_step(self.m, self.d, nstep=10)


def add_table(world):
    ET.SubElement(
        world,
        "geom",
        name="table",
        type="box",
        pos=".57 -.18 .79",
        size=".25 .23 .02",
        rgba=".53 .29 .16 1",
    )
    for x in (0.36, 0.78):
        for y in (-0.37, 0.01):
            ET.SubElement(
                world,
                "geom",
                type="box",
                pos=f"{x} {y} .385",
                size=".025 .025 .385",
                rgba=".26 .15 .10 1",
            )
    b = ET.SubElement(world, "body", name="bottle", pos=".55 -.176 .921")
    ET.SubElement(b, "freejoint")
    ET.SubElement(
        b,
        "geom",
        name="bottle_wall",
        type="cylinder",
        size=".033 .11",
        mass=".24",
        friction="1.6 .01 .001",
        condim="4",
        solref=".004 1",
        rgba=".06 .4 .88 1",
    )
    ET.SubElement(
        b,
        "geom",
        type="cylinder",
        size=".021 .012",
        pos="0 0 .122",
        mass=".01",
        rgba=".95 .2 .06 1",
    )
