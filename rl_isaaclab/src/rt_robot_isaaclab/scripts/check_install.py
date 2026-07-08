from __future__ import annotations

import argparse
import os

from rt_robot_isaaclab.isaac_paths import ensure_isaaclab_source_paths


def main() -> None:
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").upper() not in {"YES", "Y", "1", "TRUE"}:
        raise SystemExit("Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA.")

    ensure_isaaclab_source_paths()

    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser()
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args([])
    args.headless = True
    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app

    import torch
    import isaaclab  # noqa: F401
    import isaaclab_tasks  # noqa: F401
    import isaaclab_rl  # noqa: F401
    import rt_robot_isaaclab.tasks  # noqa: F401

    print("isaaclab import ok")
    print(f"torch={torch.__version__}")
    print(f"cuda_available={torch.cuda.is_available()}")
    if torch.cuda.is_available():
        print(f"gpu={torch.cuda.get_device_name(0)}")
    simulation_app.close()


if __name__ == "__main__":
    main()
