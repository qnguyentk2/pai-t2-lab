"""Visual props only. No contact dynamics or grasping."""

import xml.etree.ElementTree as ET


def add_bottle_table(root):
    world = root.find("worldbody")

    def prop(shape, pos, size, color):
        ET.SubElement(
            world,
            "geom",
            type=shape,
            pos=pos,
            size=size,
            rgba=color + " 1",
            contype="0",
            conaffinity="0",
        )

    prop("box", "1.3 0 .79", ".32 .46 .03", ".58 .32 .15")
    for x in (1.04, 1.56):
        for y in (-0.4, 0.4):
            prop("box", f"{x} {y} .38", ".025 .025 .38", ".28 .18 .12")
    prop("cylinder", "1.3 0 .93", ".05 .11", ".03 .45 .95")
    prop("cylinder", "1.3 0 .94", ".051 .029", ".96 .98 1")
    prop("cylinder", "1.3 0 1.055", ".026 .015", ".03 .45 .95")
    prop("cylinder", "1.3 0 1.085", ".029 .015", ".95 .18 .05")
