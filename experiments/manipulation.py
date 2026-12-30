"""Manual gripper experiment. C/O close/open, W/S lift/lower, R reset."""

import time

import glfw
import mujoco as mj

from pai_lab.manipulation import Bench
from pai_lab.sensors import Monitor
from pai_lab.viewer import window


def draw(bench, ctx, scene, opt, width, height, *, sensors=False):
    m, d = bench.m, bench.d
    mj.mj_forward(m, d)
    split = 365 if sensors else width * 2 // 5
    for left, w, center, distance, azimuth, elevation in (
        (0, split, (0.20, -0.1, 0.9), 2.15, 135, -18),
        (split, width - split, (0.54, -0.176, 1.01), 0.73, 142, -28),
    ):
        if sensors and not left:
            continue
        cam = mj.MjvCamera()
        cam.lookat[:] = center
        cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
        area = mj.MjrRect(left, 0, w, height)
        mj.mjv_updateScene(m, d, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
        mj.mjr_render(area, scene, ctx)
        if left:
            height_cm = (d.body("bottle").xpos[2] - 0.92) * 100
            mj.mjr_overlay(0, 0, area, f"Bottle center rise: {height_cm:+.1f} cm", "", ctx)
            mj.mjr_overlay(
                0,
                2,
                area,
                "C / O  close / open     W / S  lift / lower     R  reset     Esc  exit",
                "",
                ctx,
            )
        else:
            mj.mjr_overlay(0, 0, area, "T2  /  JZ gripper    |    Fixed base", "", ctx)


def main(*, sensors=False):
    bench = Bench()
    monitor = Monitor(bench.m) if sensors else None
    with window(bench.m, "T2 manipulation", 1200, 680) as (win, ctx, scene, opt):

        def held(key):
            return int(glfw.get_key(win, key) == glfw.PRESS)

        last = time.monotonic()
        lag = 0.0
        while not glfw.window_should_close(win):
            glfw.poll_events()
            if held(glfw.KEY_ESCAPE):
                break
            now = time.monotonic()
            lag += min(0.05, now - last)
            last = now
            if held(glfw.KEY_R):
                bench.reset()
                lag = 0.0
            close = held(glfw.KEY_C) - held(glfw.KEY_O)
            up = held(glfw.KEY_W) - held(glfw.KEY_S)
            while lag >= 0.01:
                bench.step(close, up)
                lag -= 0.01
            w, h = glfw.get_framebuffer_size(win)
            if w and h:
                draw(bench, ctx, scene, opt, w, h, sensors=sensors)
                if monitor:
                    monitor.draw(win, bench.d, ctx, w, h)
                glfw.swap_buffers(win)
            else:
                glfw.wait_events_timeout(0.1)


if __name__ == "__main__":
    main()
