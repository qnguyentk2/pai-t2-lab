"""Manual controls and an open-loop regression sequence for a known table layout."""

import sqlite3
import time
from datetime import datetime

import glfw
import mujoco as mj
import numpy as np
import torch

from pai_lab.camera import camera_views, draw
from pai_lab.integrated import Integrated
from pai_lab.recording import playback, record, save_snapshot
from pai_lab.sensors import Monitor, contact_loads
from pai_lab.viewer import window


def trial(robot):
    """Yield one label per 20 ms policy tick. No object pose or sensor feedback sets commands."""
    robot.reset()
    if not np.isclose(robot.dt, 0.02):
        raise ValueError("Timed trial requires 50 Hz")
    for tick in range(660):
        robot.reach = np.clip((tick - 180) / 90, 0, 1)
        robot.grip = (
            np.clip((tick - 420) * 0.02, 0, 0.62)
            if tick < 560
            else max(0, 0.62 - (tick - 560) * 0.02)
        )
        robot.lift = np.clip((tick - 470) * 0.006, 0, 0.27)
        robot.step(0.5 if 100 <= tick < 275 else 0.0)
        yield next(
            label
            for stop, label in (
                (100, "Stand"),
                (180, "Walk"),
                (275, "Approach"),
                (420, "Settle"),
                (470, "Close"),
                (515, "Lift"),
                (560, "Hold"),
                (660, "Release"),
            )
            if tick < stop
        )


class Guided:
    """Run the same trial in segments. Waiting never advances the physics clock."""

    def __init__(self, robot):
        self.robot = robot
        self.sequence = trial(robot)
        self.waiting = False
        self.failed = False
        self.done = False
        self.label = "Approach"

    def advance(self):
        if self.waiting and not self.failed:
            self.waiting = False

    def step(self):
        if self.waiting or self.done:
            return
        phase = next(self.sequence, None)
        if phase is None:
            self.done = True
            return
        self.label = phase
        # Stop after the last tick of each phase, before the next command.
        tick = round(self.robot.data.time / self.robot.dt)
        if tick == 420:
            self.waiting = True
            self.label = "Enter: close fingers"
        elif tick in (470, 560):
            self.waiting = True
            m, d = self.robot.model, self.robot.data
            loads = contact_loads(m, d)
            if not all(loads.get(("bottle", f"right_link{i}"), 0) > 0 for i in (3, 4)):
                self.failed = True
                self.label = "Grip missed - G: retry"
            elif tick == 470:
                self.label = "Grip OK - Enter: lift"
            elif ("bottle", "world") in loads or d.body("bottle").xpos[2] < 1.0:
                self.failed = True
                self.label = "Lift missed - G: retry"
            else:
                self.label = "Lift OK - Enter: release"


def check(robot):
    m, d = robot.model, robot.data
    minimum = float("inf")
    held = 0
    for phase in trial(robot):
        minimum = min(minimum, d.qpos[2])
        if phase == "Stand":
            start_x = d.qpos[0]
            initial = d.body("bottle").xpos[2]
        if phase == "Hold":
            loads = contact_loads(m, d)
            rise = d.body("bottle").xpos[2] - initial
            if (
                rise > 0.08
                and all(loads.get(("bottle", f"right_link{i}"), 0) > 0 for i in (3, 4))
                and ("bottle", "world") not in loads
            ):
                held += 1
    table = m.geom("table").id
    wall = m.geom("bottle_wall").id
    landed = any({c.geom1, c.geom2} == {wall, table} for c in d.contact if c.efc_address >= 0)
    dx = d.qpos[0] - start_x
    print(
        f"Walk {dx:.3f} m | min base z {minimum:.3f} m | end hold rise {rise:.3f} m | held {held}/45 | on table {landed}"
    )
    if not (dx > 1.5 and minimum > 0.8 and held >= 35 and landed and np.isfinite(d.qpos).all()):
        raise RuntimeError("Integrated trial outside fixture bounds")


def manual(robot, held):
    def axis(positive, negative):
        return int(held(positive)) - int(held(negative))

    robot.grip = np.clip(robot.grip + 0.02 * axis(glfw.KEY_C, glfw.KEY_O), 0, 0.62)
    robot.reach = np.clip(robot.reach + axis(glfw.KEY_E, glfw.KEY_Q) / 90, 0, 1)
    robot.lift = np.clip(robot.lift + 0.006 * axis(glfw.KEY_U, glfw.KEY_J), -0.04, 0.32)
    robot.head = np.clip(
        robot.head
        + 0.016
        * np.array([axis(glfw.KEY_LEFT, glfw.KEY_RIGHT), axis(glfw.KEY_DOWN, glfw.KEY_UP)]),
        [-1.09, -0.31],
        [1.09, 0.40],
    )
    robot.step(
        0.5 * held(glfw.KEY_W) - 0.2 * held(glfw.KEY_S), 0.45 * axis(glfw.KEY_A, glfw.KEY_D)
    )


class Display:
    def __init__(self, m):
        self.monitor = Monitor(m)
        self.replaying = False
        self.views = camera_views(m)
        # mj_forward in the camera grid must not change the physics solver state.
        self.snapshot = mj.MjData(m)

    def render(self, robot, view, w, h, mode, phase):
        win, ctx, scene, opt = view
        m, d = robot.model, robot.data
        cam = self.views[0]
        cam.lookat[:] = [d.qpos[0] + 0.35, d.qpos[1], 0.8]
        cam.distance, cam.azimuth, cam.elevation = 2.5, 135, -16
        home = robot.room is not None
        if home:
            opt.geomgroup[4] = opt.geomgroup[5] = int(mode != 1)
            cam.lookat[:] = [*d.qpos[:2], 0.55]
            cam.distance, cam.azimuth, cam.elevation = 4.2, 90, -73
            if mode == 2:
                cam.lookat[2] = 0.84
                cam.distance, cam.azimuth, cam.elevation = 1.96, 110, -39
            if m.nlight > 1 and m.light_type[0] == mj.mjtLightType.mjLIGHT_DIRECTIONAL:
                m.light_active[0] = mode != 1
        if mode == 2:
            self.snapshot.qpos[:] = d.qpos
            draw(
                m,
                self.snapshot,
                self.views,
                ctx,
                scene,
                opt,
                w,
                h,
                caption=f"{phase}   1 Walk   3 Hand   R Reset"
                if home
                else f"{phase}   {d.time:.1f}s\n1 Overview   3 Hand\nG Guide   R Reset",
            )
            return
        if mode == 3:
            cam.lookat[:] = d.body("right_wrist_roll_link").xpos + [0.16, 0, 0.03]
            cam.distance, cam.azimuth, cam.elevation = 0.86, 138, -25
        area = mj.MjrRect(365, 0, w - 365, h)
        mj.mjv_updateScene(m, d, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
        mj.mjr_render(area, scene, ctx)
        if home:
            status = f"Home | {phase}    1 Walk    2 Cameras    3 Hand"
        else:
            rise = (d.body("bottle").xpos[2] - 0.92) * 100
            status = (
                f"{phase}   |   Bottle rise {rise:+.1f} cm\n1 Overview    2 Cameras    3 Hand"
            )
        mj.mjr_overlay(
            0,
            0,
            area,
            status,
            "",
            ctx,
        )
        mj.mjr_overlay(
            0,
            2,
            area,
            "Space Play/Pause   Left/Right Step   Home/End Seek   Up/Down Speed   Esc Exit"
            if self.replaying
            else "F5 Save   F9 Load   W/S Move   A/D Turn   R Reset   Space Pause   Esc Exit\nF Fridge   Z/X/V/B Doors   Arrows Look\nE/Q Reach   C/O Grip   U/J Lift"
            if home
            else "F5 Save   F9 Load   G Guide    T Demo    R Reset    Space Pause    Esc Exit\nW/S Move   A/D Turn   Arrows Look\nE/Q Reach   C/O Grip   U/J Lift",
            "",
            ctx,
        )
        self.monitor.draw(win, d, ctx, w, h)


def review(run, mode, rate):
    robot = run.robot
    with window(robot.model, "T2 replay", 1340, 700) as view:
        win = view[0]
        display = Display(robot.model)
        display.replaying = True
        paused = False
        index = run.index
        first = True

        def on_key(win, key, scancode, action, mods):
            nonlocal mode, rate, paused, index
            if action not in (glfw.PRESS, glfw.REPEAT):
                return
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(win, True)
            elif key in (glfw.KEY_1, glfw.KEY_2, glfw.KEY_3):
                mode = key - glfw.KEY_0
            elif key == glfw.KEY_SPACE and action == glfw.PRESS:
                if paused and index == run.last:
                    index = 0
                paused = not paused
            elif key in (glfw.KEY_UP, glfw.KEY_DOWN):
                rate = min(2, rate * 2) if key == glfw.KEY_UP else max(0.25, rate / 2)
            elif key in (glfw.KEY_LEFT, glfw.KEY_RIGHT, glfw.KEY_HOME, glfw.KEY_END):
                paused = True
                index = {
                    glfw.KEY_LEFT: max(0, index - 1),
                    glfw.KEY_RIGHT: min(run.last, index + 1),
                    glfw.KEY_HOME: 0,
                    glfw.KEY_END: run.last,
                }[key]

        glfw.set_key_callback(win, on_key)
        while not glfw.window_should_close(win):
            start = time.monotonic()
            was_playing = not paused
            glfw.poll_events()
            if was_playing and not paused and index < run.last and not first:
                index += 1
            first = False
            if index != run.index:
                if index != run.index + 1:
                    display.monitor.previous = None
                run.seek(index)
            display.monitor.recorded_loads = run.loads
            paused = paused or index == run.last
            label = f"{'Paused' if paused else 'Replay'} {index}/{run.last}  {rate:g}x"
            w, h = glfw.get_framebuffer_size(win)
            if w >= 600 and h >= 360:
                display.render(robot, view, w, h, mode, label)
                glfw.swap_buffers(win)
            time.sleep(
                max(0, (robot.dt if paused else robot.dt / rate) - (time.monotonic() - start))
            )


def main(
    headless=False,
    *,
    room=None,
    mode=1,
    output=None,
    replay=None,
    resume=None,
    frame=None,
    rate=1,
):
    from experiments.home import check_walk

    torch.set_num_threads(1)
    robot = Integrated(room)
    source = None
    if replay or resume:
        with playback(robot, replay or resume) as run:
            start = frame if frame is not None else (0 if replay else run.last)
            run.seek(start)
            if replay:
                if headless:
                    for i in range(start + 1, run.last + 1):
                        run.seek(i)
                    print(f"Replay OK | frames {start}..{run.last} | {run.result}")
                    return
                return review(run, mode, rate)
            source = dict(run=resume, frame=start)
    with record(robot, output, source, trial=headless):
        if headless:
            (check_walk if room else check)(robot)
        else:
            live(robot, mode, source)


def live(robot, mode, source):
    from experiments.home import toggle

    room = robot.room
    latest = source
    with window(robot.model, "T2 integrated lab", 1340, 700) as view:
        win = view[0]
        display = Display(robot.model)
        demo = None
        guide = None
        phase = "Manual"
        paused = bool(source)
        fallen = False
        notice = ""
        notice_until = 0

        def on_key(win, key, scancode, action, mods):
            nonlocal mode, demo, guide, phase, paused, fallen, latest, notice, notice_until
            if action != glfw.PRESS:
                return
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(win, True)
            elif key in (glfw.KEY_1, glfw.KEY_2, glfw.KEY_3):
                mode = key - glfw.KEY_0
            elif key == glfw.KEY_SPACE:
                paused = not paused
            elif key in (glfw.KEY_F5, glfw.KEY_F9):
                try:
                    if key == glfw.KEY_F5:
                        name = datetime.now().strftime("snap-%Y%m%d-%H%M%S-%f")
                        save_snapshot(robot, name)
                        latest = dict(run=name, frame=0)
                        notice = "Saved " + name
                    elif latest:
                        with playback(robot, latest["run"]) as run:
                            run.seek(latest["frame"])
                        paused, fallen, guide, demo = True, False, None, None
                        display.monitor.previous = None
                        phase = "Manual"
                        notice = "Restored | Space to continue"
                    else:
                        notice = "Save with F5 first"
                except (OSError, ValueError, sqlite3.Error) as error:
                    notice = str(error)
                notice_until = time.monotonic() + 3
            elif room and key != glfw.KEY_R:
                toggle(robot, key)
            elif key in (glfw.KEY_ENTER, glfw.KEY_KP_ENTER):
                if guide and not paused and not fallen:
                    guide.advance()
            elif key in (glfw.KEY_R, glfw.KEY_T, glfw.KEY_G):
                guide = None
                demo = None
                paused = fallen = False
                display.monitor.previous = None
                if key == glfw.KEY_G:
                    guide = Guided(robot)
                    mode = 1
                elif key == glfw.KEY_T:
                    demo = trial(robot)
                else:
                    robot.reset()
                    demo = None
                    phase = "Manual"

        glfw.set_key_callback(win, on_key)

        def held(key):
            return glfw.get_key(win, key) == glfw.PRESS

        while not glfw.window_should_close(win):
            start = time.monotonic()
            glfw.poll_events()
            if not (paused or fallen):
                if guide is not None:
                    was_waiting = guide.waiting
                    guide.step()
                    if guide.waiting and not was_waiting:
                        mode = 3
                    phase = guide.label
                    if guide.done:
                        guide = None
                        phase = "Manual"
                elif demo is not None:
                    phase = next(demo, None)
                    if phase is None:
                        demo = None
                        phase = "Manual"
                else:
                    manual(robot, held)
                fallen = robot.data.qpos[2] < 0.5 or not np.isfinite(robot.data.qpos).all()
            w, h = glfw.get_framebuffer_size(win)
            if w >= 600 and h >= 360:
                label = "Fall - R to reset" if fallen else "Paused" if paused else phase
                if time.monotonic() < notice_until:
                    label = notice
                if robot.recorder:
                    label = f"REC {robot.recorder.count - 1} | {label}"
                display.render(robot, view, w, h, mode, label)
                glfw.swap_buffers(win)
            time.sleep(max(0, robot.dt - (time.monotonic() - start)))
