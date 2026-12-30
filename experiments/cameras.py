import time

import glfw

from pai_lab.camera import draw, draw_pov, pose, setup
from pai_lab.viewer import window


def main(pov=False):
    model, data, cameras = setup(pov=pov)
    render = draw_pov if pov else draw
    initial = 0 if pov else 1.94
    with window(model, "T2 camera preview", 1280, 560) as (win, ctx, scene, opt):

        def key(k):
            return int(glfw.get_key(win, k) == glfw.PRESS)

        last = time.monotonic()
        yaw, pitch, bend = 0, 0.30, initial
        while not glfw.window_should_close(win) and not key(glfw.KEY_ESCAPE):
            glfw.poll_events()
            now = time.monotonic()
            dt, last = min(0.05, now - last), now
            yaw = max(-1.09, min(1.09, yaw + dt * (key(glfw.KEY_LEFT) - key(glfw.KEY_RIGHT))))
            pitch = max(-0.31, min(0.40, pitch + dt * (key(glfw.KEY_DOWN) - key(glfw.KEY_UP))))
            bend = max(0, min(2.10, bend + dt * (key(glfw.KEY_D) - key(glfw.KEY_A))))
            if key(glfw.KEY_R):
                yaw, pitch, bend = 0, 0.30, initial
            pose(data, yaw, pitch, bend)
            w, h = glfw.get_framebuffer_size(win)
            if w >= 100 and h >= 80:
                render(model, data, cameras, ctx, scene, opt, w, h)
                glfw.swap_buffers(win)
            glfw.wait_events_timeout(max(0.001, 1 / 30 - (time.monotonic() - now)))
