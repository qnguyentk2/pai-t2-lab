import argparse

from .integrity import verify_all


def main():
    parser = argparse.ArgumentParser(
        description="Booster T2 simulation lab"
    )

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
        ],
    )

    parser.add_argument("--gripper", action="store_true", help="Monitor the JZ bench with sensors")
    parser.add_argument("--test", action="store_true", help="Run integrated trial without a window")
    args = parser.parse_args()
    if args.test and args.action != "integrated":
        parser.error("--test requires integrated")
    action = args.action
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
            raise RuntimeError(
                f"Unexpected robot: {m.nu} actuators, "
                f"{m.ncam} cameras"
            )

        print(
            f"OK | MuJoCo {mujoco.__version__} | "
            f"torch {torch.__version__} | "
            "31 actuators | 4 cameras | "
            "vendor files verified"
        )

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
