"""Exercise both render paths using an offscreen OpenGL context."""

import mujoco as mj
import numpy as np

from pai_lab.camera import draw, draw_pov, pose, setup


def main():
    w, h = 1280, 560
    gl = mj.GLContext(w, h)
    gl.make_current()
    try:
        for pov in (True, False):
            m, d, c = setup(pov=pov)
            m.vis.global_.offwidth = w
            m.vis.global_.offheight = h
            ctx = mj.MjrContext(m, 100)
            try:
                scene = mj.MjvScene(m, maxgeom=2000)
                opt = mj.MjvOption()
                opt.geomgroup[3] = 0
                pose(d, bend=0 if pov else 1.94)
                render = draw_pov if pov else draw
                render(m, d, c, ctx, scene, opt, w, h)
                out = np.empty((h, w, 3), np.uint8)
                mj.mjr_readPixels(out, None, mj.MjrRect(0, 0, w, h), ctx)
                for tile in np.split(out, 2 if pov else 4, axis=1):
                    if tile.std() < 5:
                        raise RuntimeError("Empty render")
                print(render.__name__, "OK")
            finally:
                ctx.free()
    finally:
        gl.free()


if __name__ == "__main__":
    main()
