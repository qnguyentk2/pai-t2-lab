"""Reusable window and render resources. Headless tests never start GLFW."""

from contextlib import contextmanager

import glfw
import mujoco as mj


@contextmanager
def window(model, title, width, height):
    if not glfw.init():
        raise RuntimeError("GLFW cannot start. Run on a desktop with OpenGL.")
    ctx = None
    try:
        win = glfw.create_window(width, height, "PAI-001 | " + title, None, None)
        if not win:
            raise RuntimeError("Cannot open OpenGL window")
        glfw.set_window_size_limits(win, 960, 440, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(win)
        glfw.swap_interval(1)
        ctx = mj.MjrContext(model, 100)
        scene = mj.MjvScene(model, maxgeom=2000)
        opt = mj.MjvOption()
        opt.geomgroup[3] = 0
        yield win, ctx, scene, opt
    finally:
        if ctx is not None:
            ctx.free()
        glfw.terminate()
