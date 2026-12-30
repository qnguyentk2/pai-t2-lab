"""Flat-floor sim only. One step advances one policy interval."""

import math
import sys

import mujoco as mj
import torch

from . import ASSETS, DEPLOY
from .integrity import verify_all


def _controller():
    verify_all()
    for p in (DEPLOY, ASSETS / "src"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    from booster_deploy.controllers.mujoco_controller import MujocoController
    from tasks.locomotion.robots.t2 import T2WalkTaskCfg

    class LocalController(MujocoController):
        def update_vel_command(self):
            # Commands come from the caller, never the vendor POSIX stdin loop.
            pass

    return LocalController(T2WalkTaskCfg())


class Locomotion:
    def __init__(self):
        self.controller = _controller()
        self.model = self.controller.mj_model
        self.data = self.controller.mj_data
        self.initial = self.data.qpos.copy()
        self.dt = self.controller.cfg.policy_dt
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.initial
        mj.mj_forward(self.model, self.data)
        self.stop()
        self.controller.update_state()
        self.controller.start()

    def walk(self, speed=0.5, yaw=0.0):
        """Set a persistent velocity target (m/s, rad/s) within demo limits."""
        if not (-0.2 <= speed <= 0.5 and -0.45 <= yaw <= 0.45):
            raise ValueError("Demo limits: speed [-0.2,0.5], yaw [-0.45,0.45]")
        cmd = self.controller.vel_command
        cmd.lin_vel_x = float(speed)
        cmd.lin_vel_y = 0.0
        cmd.ang_vel_yaw = float(yaw)

    def stop(self):
        self.walk(0.0, 0.0)

    stand = stop

    @torch.no_grad()
    def step(self):
        c = self.controller
        c.update_state()
        c.ctrl_step(c.policy_step())
        z = self.data.qpos[2]
        if not math.isfinite(z) or z < 0.5:
            raise RuntimeError("Trial stopped: low or invalid trunk height")
