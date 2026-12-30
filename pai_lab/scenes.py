"""Load a trusted, self-contained MJCF room without importing its Python scripts."""

import json
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path


def installed_scene():
    try:
        from pai_homelab import scene_path
    except ModuleNotFoundError as exc:
        if exc.name != "pai_homelab":
            raise
        raise FileNotFoundError(
            "No Home environment installed. Install your trusted scene package "
            "in this virtual environment or pass --scene FILE."
        ) from exc
    return scene_path()


@dataclass(frozen=True)
class Room:
    path: Path
    spawn: tuple[float, float, float]

    @classmethod
    def load(cls, path=None, spawn=None):
        path = Path(path or os.getenv("PAI_HOME_XML") or installed_scene()).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Missing {path}. Set PAI_HOME_XML or pass --scene FILE.")
        if spawn is None:
            config = path.with_suffix(".json")
            if not config.is_file():
                raise ValueError(f"Provide --spawn X Y DEGREES or {config} with a spawn array.")
            spawn = json.loads(config.read_text(encoding="utf-8-sig"))["spawn"]
        if not isinstance(spawn, (tuple, list)) or len(spawn) != 3:
            raise ValueError("spawn must contain x, y and yaw in degrees")
        pose = tuple(map(float, spawn))
        if not all(map(math.isfinite, pose)):
            raise ValueError("Invalid spawn coordinates")
        return cls(path, pose)

    def attach(self, robot):
        room = ET.parse(self.path).getroot()
        allowed = {"compiler", "worldbody", "asset", "actuator", "visual", "statistic", "option"}
        if room.tag != "mujoco" or any(node.tag not in allowed for node in room):
            raise ValueError("Expected a self-contained room MJCF")
        if room.find("worldbody") is None or room.find(".//*[@file]") is not None:
            raise ValueError("Room needs a worldbody and no external assets")
        if room.find("compiler") is None or room.find("compiler").get("angle") != "radian":
            raise ValueError("Use compiler angle=radian")
        world = robot.find("worldbody")
        for node in list(world):
            if node.tag == "light" or node.get("name") == "floor":
                world.remove(node)
        # Append room bodies after the free robot. Preserve the robot solver and timestep.
        world.extend(room.find("worldbody"))
        for tag in ("visual", "statistic"):
            if room.find(tag) is not None:
                if robot.find(tag) is not None:
                    robot.remove(robot.find(tag))
                robot.append(room.find(tag))
        assets = robot.find("asset")
        if room.find("asset/texture[@type='skybox']") is not None:
            for sky in assets.findall("texture[@type='skybox']"):
                assets.remove(sky)
        if room.find("asset") is not None:
            assets.extend(room.find("asset"))
        if room.find("actuator") is not None:
            robot.find("actuator").extend(room.find("actuator"))
