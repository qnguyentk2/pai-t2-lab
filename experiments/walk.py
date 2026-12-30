"""Replay the 2/4/3-second baseline; optionally continue in manual mode."""

import json
import time
from contextlib import nullcontext
from datetime import UTC, datetime

import glfw
import mujoco as mj
import torch

from pai_lab import ROOT
from pai_lab.integrity import LOCK
from pai_lab.locomotion import Locomotion
from pai_lab.sensors import Monitor
from pai_lab.viewer import window


def trial(robot):
    robot.reset()
    min_z = robot.data.qpos[2]
    for phase, seconds, v in [("STAND", 2, 0.0), ("WALK", 4, 0.5), ("STOP", 3, 0.0)]:
        robot.walk(v)
        for _ in range(round(seconds / robot.dt)):
            robot.step()
            min_z = min(min_z, robot.data.qpos[2])
            yield phase
        if phase == "STAND":
            start = robot.data.qpos[0]
        if phase == "WALK":
            end = robot.data.qpos[0]
    return {
        "walk_dx": float(end - start),
        "after_zero_dx": float(robot.data.qpos[0] - end),
        "min_z": float(min_z),
        "final_z": float(robot.data.qpos[2]),
    }


def record(result):
    print(
        "Walk dx={walk_dx:.4f} m | after zero dx={after_zero_dx:.4f} m | min z={min_z:.3f} m | final z={final_z:.3f} m".format(
            **result
        )
    )
    stamp = datetime.now(UTC)
    log = ROOT / "logs" / stamp.strftime("walk-%Y%m%dT%H%M%S-%fZ.json")
    log.parent.mkdir(exist_ok=True)
    log.write_text(
        json.dumps(
            {
                "utc": stamp.isoformat(),
                "mujoco": mj.__version__,
                "torch": torch.__version__,
                "revisions": {k: v["revision"] for k, v in LOCK.items()},
                "scenario": "flat_2s_4s_3s_0.5mps",
                "units": "m",
                "result": result,
            },
            indent=2,
        ),
        encoding="utf8",
    )
    print("Saved", log)
    if not (
        1.5 < result["walk_dx"] < 2.5
        and abs(result["after_zero_dx"]) < 0.5
        and result["min_z"] > 0.8
    ):
        raise RuntimeError("Outside lab smoke-test bounds; inspect log.")


def main(headless=False, *, sensors=False):
    torch.set_num_threads(1)
    robot = Locomotion()
    m, d = robot.model, robot.data
    monitor = Monitor(m) if sensors else None
    with nullcontext() if headless else window(m, "T2 locomotion", 1100, 690) as view:
        if view:
            win, ctx, scene, opt = view
            cam = mj.MjvCamera()
            cam.distance, cam.azimuth, cam.elevation = 3.3, 120, -15

            def held(key):
                return int(glfw.get_key(win, key) == glfw.PRESS)

        demo = trial(robot)
        last_r = False
        while True:
            now = time.monotonic()
            if view:
                glfw.poll_events()
                if glfw.window_should_close(win) or held(glfw.KEY_ESCAPE):
                    break
                r = held(glfw.KEY_R)
                if r and not last_r:
                    demo = trial(robot)
                last_r = r
            if demo is not None:
                try:
                    phase = next(demo)
                except StopIteration as done:
                    record(done.value)
                    if headless:
                        return
                    demo = None
                    continue
            else:
                phase = "MANUAL"
                robot.walk(
                    0.5 * held(glfw.KEY_W) - 0.2 * held(glfw.KEY_S),
                    0.45 * (held(glfw.KEY_A) - held(glfw.KEY_D)),
                )
                robot.step()
            if view:
                w, h = glfw.get_framebuffer_size(win)
                if w and h:
                    offset = 365 if monitor else 0
                    area = mj.MjrRect(offset, 0, max(1,w-offset), h)
                    cam.lookat[:] = [d.qpos[0] + 0.22, d.qpos[1], 0.78]
                    mj.mjv_updateScene(m, d, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
                    mj.mjr_render(area, scene, ctx)
                    mj.mjr_overlay(
                        0,
                        0,
                        area,
                        f"T2 / {phase}  {d.time:.1f} s   X {d.qpos[0]:.2f} m   Z {d.qpos[2]:.2f} m",
                        "",
                        ctx,
                    )
                    mj.mjr_overlay(
                        0,
                        2,
                        area,
                        "After 9 s: W/S move   A/D turn   Release to stop   R replay   Esc exit",
                        "",
                        ctx,
                    )
                    if monitor:
                        monitor.draw(win, d, ctx, w, h)
                    glfw.swap_buffers(win)
                time.sleep(max(0.0, robot.dt - (time.monotonic() - now)))
