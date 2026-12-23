"""Backward-compatible facade re-exporting Eye-in-Hand calibration and vision planning APIs."""
from __future__ import annotations

from services.hand_eye import (
    CONFIG_PATH,
    DEFAULT_HAND_EYE,
    calibrate_touch_offset,
    cam_to_base,
    flange_to_cam_matrix,
    load_hand_eye,
    normalize_hand_eye,
    plan_vision_target,
    save_hand_eye,
)

__all__ = [
    'CONFIG_PATH',
    'DEFAULT_HAND_EYE',
    'normalize_hand_eye',
    'load_hand_eye',
    'save_hand_eye',
    'flange_to_cam_matrix',
    'cam_to_base',
    'calibrate_touch_offset',
    'plan_vision_target',
]
