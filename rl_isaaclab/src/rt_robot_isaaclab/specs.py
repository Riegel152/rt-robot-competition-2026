from __future__ import annotations

import math
import shutil
import tempfile
from pathlib import Path

RL_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = RL_ROOT / "configs"


def _ascii_cached_asset_path(source: Path) -> Path:
    cache_dir = Path(tempfile.gettempdir()) / "rt_robot_isaaclab"
    cache_dir.mkdir(parents=True, exist_ok=True)
    cached = cache_dir / source.name
    if not cached.exists() or cached.stat().st_mtime < source.stat().st_mtime:
        shutil.copy2(source, cached)
    return cached


ASSET_URDF_PATH = _ascii_cached_asset_path(RL_ROOT / "assets" / "rt_robot_12dof.urdf")
ASSET_USD_CACHE_DIR = Path(tempfile.gettempdir()) / "rt_robot_isaaclab" / "usd_cache"
ASSET_USD_PATH = ASSET_USD_CACHE_DIR / f"{ASSET_URDF_PATH.stem}.usd"

SERVO_IDS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12)
JOINT_NAMES = (
    "RH_HIP",
    "LF_KNEE",
    "LH_HIP",
    "RF_KNEE",
    "LF_HIP",
    "RH_KNEE",
    "RF_HIP",
    "LH_KNEE",
    "LF_ROLL",
    "RF_ROLL",
    "RH_ROLL",
    "LH_ROLL",
)

ACTION_DIM = 12
OBS_DIM = 62

SERVO_CENTER_TICK = 500
SERVO_MIN_TICK = 0
SERVO_MAX_TICK = 1000
RESIDUAL_LIMIT_TICKS = 20

# HTS/Hiwonder 0..1000 position range is treated as roughly 240 degrees for v1.
TICK_TO_RAD = math.radians(240.0 / 1000.0)
RESIDUAL_LIMIT_RAD = RESIDUAL_LIMIT_TICKS * TICK_TO_RAD
CPG_HIP_AMP_RAD = 70 * TICK_TO_RAD
CPG_KNEE_AMP_RAD = 90 * TICK_TO_RAD
CPG_ROLL_AMP_RAD = 18 * TICK_TO_RAD
