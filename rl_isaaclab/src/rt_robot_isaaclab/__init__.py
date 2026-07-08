"""RT robot Isaac Lab package.

The top-level package intentionally avoids importing Isaac Lab so pure Torch
tools can run without starting Omniverse Kit.
"""

from .specs import ACTION_DIM, OBS_DIM, JOINT_NAMES, SERVO_IDS

__all__ = ["ACTION_DIM", "OBS_DIM", "JOINT_NAMES", "SERVO_IDS"]

