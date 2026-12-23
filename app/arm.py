"""Backward-compatible facade re-exporting arm hardware, safety, and controller APIs."""
from __future__ import annotations

from core.config import ARM_PROFILES, HOME_POSE, HOME_SPEED, INITIAL, LIMITS, PARK_POSE, PARK_SPEED
from core.errors import Refused, require
from core.safety import fk_min_z, in_range, plan_safe_home, segment_min_z as _seg_min_z
from hardware.arm_driver import Hardware, detect_arm_hardware, fresh, healthy
from services.controller import Controller

__all__ = [
    'ARM_PROFILES',
    'HOME_POSE',
    'HOME_SPEED',
    'INITIAL',
    'LIMITS',
    'PARK_POSE',
    'PARK_SPEED',
    'Refused',
    'require',
    'in_range',
    'fk_min_z',
    '_seg_min_z',
    'plan_safe_home',
    'fresh',
    'healthy',
    'detect_arm_hardware',
    'Hardware',
    'Controller',
]
