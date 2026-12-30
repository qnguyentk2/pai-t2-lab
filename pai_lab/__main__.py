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
            "manipulation",
        ],
    )

    action = parser.parse_args().action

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