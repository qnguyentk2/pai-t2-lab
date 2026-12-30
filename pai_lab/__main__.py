import argparse

from .integrity import verify_all


def main():
    parser = argparse.ArgumentParser(description="Booster T2 simulation lab")

    parser.add_argument(
        "action",
        choices=[
            "doctor",
            "pov",
            "cameras",
            "walk",
            "smoke",
            "sensors",
            "manipulation",
            "integrated",
            "home",
        ],
    )

    parser.add_argument(
        "--gripper", action="store_true", help="Monitor the JZ bench with sensors"
    )
    parser.add_argument(
        "--test", action="store_true", help="Run integrated trial without a window"
    )
    parser.add_argument("--scene", help="Private MJCF room file")
    parser.add_argument("--spawn", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"))
    view = parser.add_mutually_exclusive_group()
    for flag, mode in (("walk", 1), ("sensors", 1), ("cameras", 2), ("manipulation", 3)):
        view.add_argument("--" + flag, dest="mode", action="store_const", const=mode)
    args = parser.parse_args()
    action = args.action
    if args.test and action not in ("integrated", "home"):
        parser.error("--test requires integrated or home")
    if action != "home" and any((args.scene, args.spawn, args.mode)):
        parser.error("Scene and initial view options require home")
    if args.gripper and action != "sensors":
        parser.error("--gripper requires sensors")

    if action in ("doctor", "pov", "cameras"):
        verify_all()

    if action == "doctor":
        import mujoco
        import torch

        from .camera import setup

        m, _, _ = setup()

        if (m.nu, m.ncam) != (31, 4):
            raise RuntimeError(f"Unexpected robot: {m.nu} actuators, {m.ncam} cameras")

        print(
            f"OK | MuJoCo {mujoco.__version__} | "
            f"torch {torch.__version__} | "
            "31 actuators | 4 cameras | "
            "vendor files verified"
        )

    elif action == "home":
        import xml.etree.ElementTree as ET

        from experiments.integrated import main as integrated

        from .scenes import Room

        try:
            room = Room.load(args.scene, args.spawn)
            integrated(headless=args.test, room=room, mode=args.mode or 1)
        except (OSError, ValueError, TypeError, KeyError, ET.ParseError) as error:
            parser.error(str(error))
    elif action == "integrated":
        from experiments.integrated import main as integrated

        integrated(headless=args.test)

    elif action == "sensors":
        if args.gripper:
            from experiments.manipulation import main as monitor
        else:
            from experiments.walk import main as monitor
        monitor(sensors=True)

    elif action == "manipulation":
        from experiments.manipulation import main as manipulate

        manipulate()

    elif action in ("pov", "cameras"):
        from experiments.cameras import main as camera

        camera(pov=action == "pov")

    elif action in ("walk", "smoke"):
        from experiments.walk import main as walk

        walk(headless=action == "smoke")


if __name__ == "__main__":
    main()
