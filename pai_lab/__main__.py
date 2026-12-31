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
    parser.add_argument("--record", metavar="RUN", help="Record policy ticks under logs/runs")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--replay", metavar="RUN", help="Review a saved run")
    source.add_argument("--resume", metavar="RUN", help="Continue manually from a saved frame")
    parser.add_argument("--frame", type=int, help="Zero-based start frame")
    parser.add_argument("--rate", type=float, choices=(0.25, 0.5, 1, 2), help="Replay speed")
    args = parser.parse_args()
    action = args.action
    if action not in ("home", "integrated") and any(
        value is not None
        for value in (args.record, args.replay, args.resume, args.frame, args.rate)
    ):
        parser.error("Experiment tools require home or integrated")
    if args.test and action not in ("home", "integrated"):
        parser.error("--test requires integrated or home")
    if args.replay and args.record:
        parser.error("Use --resume to record a new branch")
    if args.test and args.resume:
        parser.error("--resume is interactive. Use --replay --test for headless verification")
    if args.rate is not None and not args.replay:
        parser.error("--rate requires --replay")
    if args.frame is not None and (args.frame < 0 or not (args.resume or args.replay)):
        parser.error("--frame requires --resume or --replay and a nonnegative index")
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

    elif action in ("home", "integrated"):
        import sqlite3
        import xml.etree.ElementTree as ET

        from experiments.integrated import main as integrated

        from .scenes import Room

        try:
            room = Room.load(args.scene, args.spawn) if action == "home" else None
            integrated(
                headless=args.test,
                room=room,
                mode=args.mode or 1,
                output=args.record,
                replay=args.replay,
                resume=args.resume,
                frame=args.frame,
                rate=args.rate or 1,
            )
        except (OSError, ValueError, TypeError, KeyError, ET.ParseError, sqlite3.Error) as error:
            parser.error(str(error))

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
