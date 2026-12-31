"""Free-base T2 JZ. Only the integrated world advances physics."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import torch

from .camera import attach_cameras
from .integrity import verify
from .locomotion import Locomotion
from .manipulation import BASE, ENTRY, MODEL, SIGNS, add_table


def build(room=None):
    if not BASE.is_dir():
        raise FileNotFoundError("Run python -m tools.setup_gripper first")
    verify(BASE, ENTRY)
    root = ET.parse(MODEL / "T2_31dof_JZgripper.xml").getroot()
    root.find("compiler").set("meshdir", (MODEL / "meshes").as_posix())
    root.find("option").attrib.update(integrator="implicitfast", cone="elliptic", impratio="50")
    world = root.find("worldbody")
    # Finger contact with the environment, without collisions between coupled links.
    for side in ("left", "right"):
        for i in range(1, 7):
            body = world.find(f".//body[@name='{side}_link{i}']")
            body.find("joint").attrib.update(armature="0.001", damping="0.3")
            body.find("geom[@class='collision']").attrib.update(
                contype="2", conaffinity="1", friction="1.6 .01 .001", condim="4", solref=".004 1"
            )
    attach_cameras(root)
    if room is None:
        add_table(world)
    else:
        room.attach(root)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Integrated:
    def __init__(self, room=None):
        self.room = room
        self.recorder = None
        m = self.model = build(room)
        self.data = mj.MjData(m)
        self.policy = Locomotion()
        c = self.policy.controller
        self.dt = self.policy.dt
        self.steps = round(self.dt / m.opt.timestep)
        self.names = list(c.robot.cfg.joint_names)
        self.q = np.array([m.joint(n).qposadr[0] for n in self.names])
        self.v = np.array([m.joint(n).dofadr[0] for n in self.names])
        self.a = np.array([m.actuator(n).id for n in self.names])
        self.fingers = np.array(
            [
                [m.actuator(f"{side}_joint{i}").id for i in range(1, 7)]
                for side in ("left", "right")
            ]
        )
        self.fq = m.jnt_qposadr[m.actuator_trnid[self.fingers, 0]]
        self.kp = c.robot.joint_stiffness.numpy().copy()
        self.kd = c.robot.joint_damping.numpy().copy()
        self.limit = c.robot.effort_limit.numpy()
        self.arm = [
            self.names.index(f"right_{key}_joint")
            for key in (
                "shoulder_pitch",
                "shoulder_roll",
                "elbow_pitch",
                "elbow_yaw",
                "wrist_pitch",
                "wrist_yaw",
                "wrist_roll",
            )
        ]
        self.neck = [self.names.index(n) for n in ("aa_head_yaw_joint", "head_pitch_joint")]
        controlled = set(self.a) | set(self.fingers.flat)
        self.room_controls = sorted(set(range(m.nu)) - controlled)
        if (
            controlled != set(range(43))
            or (room is None and self.room_controls)
            or not np.isclose(self.steps * m.opt.timestep, self.dt)
        ):
            raise ValueError("Incompatible actuator map or controller period")
        self.reset()

    def reset(self):
        m, d = self.model, self.data
        self.policy.reset()
        mj.mj_resetData(m, d)
        d.qpos[:7] = self.policy.initial[:7]
        d.qpos[self.q] = self.policy.initial[7:]
        if self.room is None:
            d.qpos[:2] = [-2.2 + 0.215, -0.482]
        else:
            x, y, degrees = self.room.spawn
            half = np.deg2rad(degrees) / 2
            d.qpos[:2] = [x, y]
            d.qpos[3:7] = [np.cos(half), 0, 0, np.sin(half)]
        self.grip = 0.0
        self.reach = 0.0
        self.lift = 0.0
        self.head = np.zeros(2)
        mj.mj_forward(m, d)

    @torch.no_grad()
    def step(self, speed=0.0, turn=0.0):
        d = self.data
        self.policy.walk(speed, turn)
        c = self.policy.controller
        # The vendor state buffer expects a floating base and 31 joints, no props.
        state = c.mj_data
        state.qpos[:7] = d.qpos[:7]
        state.qpos[7:] = d.qpos[self.q]
        state.qvel[:6] = d.qvel[:6]
        state.qvel[6:] = d.qvel[self.v]
        state.qfrc_actuator[6:] = d.qfrc_actuator[self.v]
        c.update_state()
        target = c.policy_step().numpy().copy()
        kp, kd = self.kp.copy(), self.kd.copy()
        if self.reach:
            arm = self.arm
            # Keep arm interpolation precision identical for Python and restored scalars.
            r = np.float64(self.reach)
            target[arm] = (1 - r) * target[arm] + r * np.array(
                [0, 1.515, 0, 1.57 + self.lift, 0, 0, 0]
            )
            kp[arm] = (1 - r) * kp[arm] + r * 350
            kd[arm] = (1 - r) * kd[arm] + r * np.array([13, 13, 7, 7, 1.8, 1.8, 1.8])
        target[self.neck] = self.head
        for _ in range(self.steps):
            torque = kp * (target - d.qpos[self.q]) - kd * d.qvel[self.v]
            d.ctrl[self.a] = np.clip(torque, -self.limit, self.limit)
            d.ctrl[self.fingers] = 24 * (np.array([[0], [self.grip]]) * SIGNS - d.qpos[self.fq])
            mj.mj_step(self.model, d)
        if self.recorder is not None:
            self.recorder.append(self)
