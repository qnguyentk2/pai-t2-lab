"""Read-only T2 telemetry. No simulation steps or control writes."""

import math

import glfw
import mujoco as mj
import numpy as np


def contact_loads(model, data):
    """Sum compressive normal loads per unordered body pair, in newtons."""
    loads = {}
    wrench = np.empty(6)
    for index, c in enumerate(data.contact):
        if c.efc_address < 0:
            continue
        mj.mj_contactForce(model, data, index, wrench)
        if wrench[0] <= 0:
            continue
        pair = tuple(sorted(model.body(model.geom_bodyid[g]).name or "world" for g in c.geom))
        loads[pair] = loads.get(pair, 0.0) + float(wrench[0])
    return loads


def vector(values):
    return "  ".join(f"{x:+.2f}" for x in values)


class Monitor:
    """One monitor per simulation. Read physics data independently of UI paging."""

    def __init__(self, model):
        self.model = model
        self.joints = [
            j for j in range(model.njnt) if model.jnt_type[j] == mj.mjtJoint.mjJNT_HINGE
        ]
        self.has_imu = {"angular-velocity", "linear-velocity"} <= {
            model.sensor(i).name for i in range(model.nsensor)
        }
        self.gripper = any(model.joint(j).name == "right_joint1" for j in self.joints)
        self.bottle = any(model.body(i).name == "bottle" for i in range(model.nbody))
        self.start = 0
        self.last_key = 0
        self.recorded_loads = None
        self.previous = None
        self.accel = None

    def imu(self, data):
        if not self.has_imu:
            return ["IMU   unavailable in this scene"]
        local = data.sensor("linear-velocity").data
        # Differentiate in world axes, not in a rotating sensor frame.
        velocity = data.site("imu").xmat.reshape(3, 3) @ local
        if self.previous is None or data.time < self.previous[0]:
            self.accel = None
        elif data.time > self.previous[0]:
            t, v = self.previous
            self.accel = (velocity - v) / (data.time - t)
        self.previous = (data.time, velocity)
        return [
            "Gyro rad/s   " + vector(data.sensor("angular-velocity").data),
            "Vel m/s      " + vector(local),
            "Est a world m/s^2  " + (vector(self.accel) if self.accel is not None else "--"),
        ]

    def lines(self, data, rows=7):
        lines = [f"T2   /   SENSORS      {data.time:.2f} s", *self.imu(data)]
        loads = self.recorded_loads
        if loads is None:
            loads = contact_loads(self.model, data)
        if self.gripper:
            angle = math.degrees(data.joint("right_joint1").qpos[0])
            lines.append(f"R finger 1   {angle:.1f} deg")
            if self.bottle:
                force = [loads.get(("bottle", f"right_link{i}"), 0) for i in (3, 4)]
                lines.append(f"Bottle contact N   F3 {force[0]:.2f}   F4 {force[1]:.2f}")
        if not self.gripper or self.has_imu:
            sides = [
                sum(
                    f
                    for pair, f in loads.items()
                    if "world" in pair and any(n.startswith(side) for n in pair)
                )
                for side in ("left_", "right_")
            ]
            lines.append(f"World N     L {sides[0]:.1f}    R {sides[1]:.1f}")
        lines.append(f"Loaded body pairs   {len(loads)}")
        stop = min(self.start + rows, len(self.joints))
        lines.extend(
            [
                "",
                f"PgUp/PgDn   {self.start + 1}-{stop} / {len(self.joints)}",
                "Joint            deg    rad/s     Nm",
            ]
        )
        for j in self.joints[self.start : stop]:
            name = (
                self.model.joint(j)
                .name.removesuffix("_joint")
                .replace("left_", "L.")
                .replace("right_", "R.")
                .replace("shoulder", "shldr")
            )
            dof = self.model.jnt_dofadr[j]
            angle = math.degrees(data.qpos[self.model.jnt_qposadr[j]])
            lines.append(
                f"{name:<15} {angle:6.1f} {data.qvel[dof]:6.2f} {data.qfrc_actuator[dof]:6.2f}"
            )
        return lines

    def draw(self, win, data, ctx, width, height):
        # Leave space for the telemetry header on smaller screens.
        rows = max(1, min(10, (height - 260) // 20))
        key = int(glfw.get_key(win, glfw.KEY_PAGE_DOWN) == glfw.PRESS) - int(
            glfw.get_key(win, glfw.KEY_PAGE_UP) == glfw.PRESS
        )
        if key and key != self.last_key:
            self.start += key * rows
        self.last_key = key
        self.start = min(max(0, self.start), max(0, len(self.joints) - rows))
        lines = self.lines(data, rows)
        area = mj.MjrRect(0, 0, min(width, 365), height)
        mj.mjr_rectangle(area, 0.04, 0.08, 0.12, 1)
        mj.mjr_overlay(0, 0, area, "\n".join(lines), "", ctx)
