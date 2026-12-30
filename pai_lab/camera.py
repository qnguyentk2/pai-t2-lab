"""PAI-001: kinematic camera preview. No vendor files are changed."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import XML
from .environment import add_bottle_table


def setup(*, pov=False):
    path = XML
    root = ET.parse(path).getroot()
    compiler = root.find("compiler")
    compiler.set("meshdir", (path.parent / compiler.get("meshdir", "meshes")).as_posix())
    attach_cameras(root, pov=pov)
    add_bottle_table(root)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    return model, data, camera_views(model)


def attach_cameras(root, *, pov=False):
    head = root.find(".//body[@name='head_pitch_link']")
    # Approximate optical center, forward +X, image right -Y, up +Z.
    ET.SubElement(
        head,
        "camera",
        name="pov",
        pos=".16 0 .06",
        xyaxes="0 -1 0 0 0 1",
        fovy="65" if pov else "94",
    )
    ET.SubElement(
        root.find(".//body[@name='waist_pitch_link']"),
        "camera",
        name="waist",
        pos=".14 0 .015",
        xyaxes="0 -1 0 .5 0 .8660254",
        fovy="94",
    )
    for side, sign in (("left", 1), ("right", -1)):
        wrist = root.find(f".//body[@name='{side}_wrist_roll_link']")
        ET.SubElement(
            wrist,
            "camera",
            name=side,
            pos=".02 0 .095",
            xyaxes=f"{sign} 0 0 0 {sign * 0.28} 1",
            fovy="80",
        )


def camera_views(model):
    outer = mj.MjvCamera()
    outer.lookat[:] = [0.62, 0, 0.78]
    outer.distance, outer.azimuth, outer.elevation = 2.7, 117, -19
    cameras = [outer]
    for name in ("pov", "waist", "left", "right"):
        cam = mj.MjvCamera()
        cam.type = mj.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = model.camera(name).id
        cameras.append(cam)
    return cameras


def pose(data, yaw=0, pitch=0.30, bend=1.94):
    data.joint("aa_head_yaw_joint").qpos[0] = yaw
    data.joint("head_pitch_joint").qpos[0] = pitch
    for side, sign in (("left", 1), ("right", -1)):
        data.joint(side + "_elbow_yaw_joint").qpos[0] = -sign * bend


# Depth is axial distance in metres. The ramp emphasizes nearby surfaces.
palette = np.array(
    [[255, 188, 66], [242, 98, 54], [128, 67, 156], [47, 69, 148], [26, 148, 175]], float
)
lut = np.stack(
    [np.interp(np.arange(256), [0, 32, 78, 145, 255], v) for v in palette.T], 1
).astype(np.uint8)


def depth_map(z, model):
    near = model.vis.map.znear * model.stat.extent
    far = model.vis.map.zfar * model.stat.extent
    meters = near * far / (near + z * (far - near))  # ZEROFAR
    color = lut[np.clip((meters - 0.5) * (255 / 5.5), 0, 255).astype(np.uint8)]
    color[(meters < 0.5) | (meters > 6)] = (11, 17, 28)
    return color, meters


def draw(model, data, cameras, context, scene, opt, w, h, *, caption=None):
    context.readDepthMap = mj.mjtDepthMap.mjDEPTH_ZEROFAR
    mj.mj_forward(model, data)
    rect = mj.MjrRect
    mj.mjr_rectangle(rect(0, 0, w, h), 0.035, 0.055, 0.085, 1)
    u = max(1, min((w - 20) // 68, (h - 12) // 28))
    a, b = 17 * u, 14 * u

    def box(col, row):
        return rect(
            (w - 4 * a - 12) // 2 + col * (a + 4),
            (h - 2 * b - 4) // 2 + (1 - row) * (b + 4),
            a,
            b,
        )

    def label(area, text):
        mj.mjr_overlay(0, 0, area, text, "", context)

    for cam, (col, row, title) in zip(
        cameras,
        [
            (0, 0, "External"),
            (1, 0, "Head"),
            (2, 0, "Waist"),
            (3, 0, "Left wrist"),
            (3, 1, "Right wrist"),
        ],
        strict=True,
    ):
        area = box(col, row)
        mj.mjv_updateScene(model, data, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
        scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
        mj.mjr_render(area, scene, context)
        if col in (1, 2):
            z = np.empty((b, a), np.float32)
            mj.mjr_readPixels(None, z, area, context)
            rgb, d = depth_map(z, model)
            target = box(col, 1)
            # A prior full-window render leaves depth values behind this 2D overlay.
            from OpenGL import GL

            GL.glPushAttrib(GL.GL_ENABLE_BIT | GL.GL_PIXEL_MODE_BIT)
            try:
                GL.glDisable(GL.GL_DEPTH_TEST)
                GL.glDisable(GL.GL_SCISSOR_TEST)
                GL.glDisable(GL.GL_LIGHTING)
                GL.glWindowPos2i(target.left, target.bottom)
                GL.glDrawPixels(a, b, GL.GL_RGB, GL.GL_UNSIGNED_BYTE, rgb)
            finally:
                GL.glPopAttrib()
            center = d[b // 2, a // 2]
            value = f"{center:.2f} m" if 0.5 <= center <= 6 else "--"
            label(target, title + " depth | " + value)
            for r in (target, area):
                x, y = r.left + a // 2, r.bottom + b // 2
                for dx, dy in ((9, 1), (1, 9)):
                    mj.mjr_rectangle(rect(x - dx // 2, y - dy // 2, dx, dy), 1, 1, 1, 1)
        label(area, title)
    panel = box(0, 1)
    label(
        panel,
        caption
        or "T2   /   CAMERA LAB\n\nArrows    Look\nA / D       Elbows\nR             Reset\nEsc          Exit\n\nDepth at crosshair",
    )
    for i in range(64):
        x = panel.left + i * a // 64
        mj.mjr_rectangle(
            rect(x, panel.bottom + 30, (i + 1) * a // 64 - i * a // 64, 9), *(lut[4 * i] / 255), 1
        )
    mj.mjr_overlay(0, 2, panel, "0.5 m", "", context)
    mj.mjr_overlay(0, 3, panel, "6 m", "", context)


def draw_pov(model, data, cameras, context, scene, opt, w, h):
    mj.mj_forward(model, data)
    for i, cam in enumerate(cameras[:2]):
        rect = mj.MjrRect(i * (w // 2), 0, w // 2, h)
        mj.mjv_updateScene(model, data, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
        mj.mjr_render(rect, scene, context)
        mj.mjr_overlay(0, 0, rect, ("External", "Robot POV")[i], "", context)
