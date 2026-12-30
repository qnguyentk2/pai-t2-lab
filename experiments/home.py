"""Short local walk check and optional manual room controls."""

import glfw
import numpy as np


def toggle(robot, key):
    keys = (glfw.KEY_F, glfw.KEY_Z, glfw.KEY_X, glfw.KEY_V, glfw.KEY_B)
    if key not in keys:
        return
    name = ("fridge", "door1", "door2", "door3", "door4")[keys.index(key)]
    try:
        index = robot.model.actuator(name).id
    except KeyError:
        return
    if index in robot.room_controls:
        low, high = robot.model.actuator_ctrlrange[index]
        robot.data.ctrl[index] = high if robot.data.ctrl[index] == low else low


def check_walk(robot):
    robot.reset()
    start = robot.data.qpos[:2].copy()
    angle = np.deg2rad(robot.room.spawn[2])
    direction = np.array([np.cos(angle), np.sin(angle)])
    minimum = float("inf")
    for seconds, speed in [(2, 0), (2.2, 0.32), (1.4, 0)]:
        for _ in range(round(seconds / robot.dt)):
            robot.step(speed)
            minimum = min(minimum, robot.data.qpos[2])
            if minimum < 0.8 or not np.isfinite(robot.data.qpos).all():
                raise RuntimeError("Unstable pose. Check the spawn and floor.")
    progress = (robot.data.qpos[:2] - start) @ direction
    if progress < 0.25:
        raise RuntimeError("Insufficient forward travel. Check clearance at spawn.")
    print(f"Home OK | forward {progress:.3f} m | min trunk {minimum:.3f} m")
