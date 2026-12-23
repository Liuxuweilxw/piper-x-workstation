"""Centralized workstation configuration, paths, arm profiles, and atomic I/O."""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile
from typing import Any

# Canonical filesystem paths
APP_DIR: Path = Path(__file__).resolve().parents[1]
PROJECT_ROOT: Path = APP_DIR.parent
WEB_DIR: Path = APP_DIR / 'web'
HAND_EYE_CONFIG_PATH: Path = APP_DIR / 'hand_eye.json'
DEFAULT_DATASETS_DIR: Path = PROJECT_ROOT / 'datasets'
DEFAULT_ORBBEC_SDK_DIR: Path = PROJECT_ROOT / 'runtime' / 'orbbec' / 'bin' / 'x64'

# Official PiPER X Modified DH parameters (d, a, alpha, theta_offset) in meters / radians.
PIPER_X_MDH: tuple[tuple[float, float, float, float], ...] = (
    (0.123, 0.0, 0.0, 3.141592653589793),
    (0.0, 0.0, 1.5707963267948966, 0.13578661580515886),
    (0.0, 0.28502999999999995, 0.0, 2.8380798966679794),
    (0.0, 0.27364, 0.0, 0.08063421144213803),
    (0.0, 0.07465999999999999, -1.5707963267948966, 1.5707963267948966),
    (0.03526, 0.0, 1.5707963267948966, 0.0),
)

# PiPER X joint limits, poses, and gripper geometry
LIMITS: list[tuple[float, float]] = [
    (-150, 150),
    (0, 180),
    (-170, 0),
    (-89, 89),
    (-89, 89),
    (-165, 165),
]
INITIAL: list[float] = [0, 36, -62, 0, 26, 0]
HOME_POSE: list[float] = [0.0] * 6
HOME_SPEED: int = 10
PARK_POSE: list[float] = [0.0, 0.0, 0.0, 34.0, 0.0, 0.0]
PARK_SPEED: int = 3
GRIPPER_TIP_LEN: float = 0.135  # 135 mm from flange to closed gripper fingertip

# Supported AgileX arm profiles
ARM_PROFILES: dict[str, dict[str, Any]] = {
    'piper_x': {
        'id': 'piper_x',
        'name': 'PiPER X',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-89, 89), (-89, 89), (-165, 165)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper': {
        'id': 'piper',
        'name': 'PiPER',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper_h': {
        'id': 'piper_h',
        'name': 'PiPER H',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-135, 135), (-89.5, 89.5), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper_l': {
        'id': 'piper_l',
        'name': 'PiPER L',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-127, 127), (-89.5, 89.5), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'nero': {
        'id': 'nero',
        'name': 'NERO (7轴)',
        'dof': 7,
        'names': ['底座', '肩部', '大臂', '肘部', '前臂', '腕部', '末端'],
        'limits': [(-155, 155), (-100, 100), (-158, 158), (-58, 123), (-158, 158), (-42, 50), (-90, 90)],
        'gripper': True,
        'default_q': [0.0, 15.0, 0.0, 40.0, 0.0, 0.0, 0.0],
    },
}

# Driver telemetry health warning thresholds
MOTOR_TEMP_WARN_C: float = 60.0
DRIVER_TEMP_WARN_C: float = 65.0
VOLTAGE_LOW_WARN_V: float = 21.5
CURRENT_HIGH_WARN_A: float = 3.5

# HTTP API & session security constants
MAX_API_BODY_BYTES: int = 16384
TICKET_TTL_S: float = 1.5
IDLE_SHUTDOWN_S: float = 120.0


def atomic_write_json(path: Path, payload: Any) -> None:
    """Atomically write UTF-8 JSON to ``path`` using temp-file + ``os.replace``."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(payload, ensure_ascii=False, indent=2)
    fd, tmp_name = tempfile.mkstemp(prefix=f'.{target.name}.', suffix='.tmp', dir=str(target.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, target)
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise


__all__ = [
    'APP_DIR',
    'PROJECT_ROOT',
    'WEB_DIR',
    'HAND_EYE_CONFIG_PATH',
    'DEFAULT_DATASETS_DIR',
    'DEFAULT_ORBBEC_SDK_DIR',
    'PIPER_X_MDH',
    'LIMITS',
    'INITIAL',
    'HOME_POSE',
    'HOME_SPEED',
    'PARK_POSE',
    'PARK_SPEED',
    'GRIPPER_TIP_LEN',
    'ARM_PROFILES',
    'MOTOR_TEMP_WARN_C',
    'DRIVER_TEMP_WARN_C',
    'VOLTAGE_LOW_WARN_V',
    'CURRENT_HIGH_WARN_A',
    'MAX_API_BODY_BYTES',
    'TICKET_TTL_S',
    'IDLE_SHUTDOWN_S',
    'atomic_write_json',
]
