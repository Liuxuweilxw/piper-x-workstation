"""Backward-compatible facade re-exporting Orbbec depth camera APIs."""
from __future__ import annotations

from core.errors import DepthError
from hardware.depth_camera import DEFAULT_SDK_DIR, DepthCamera, encode_rgb_bmp, measure_depth_point
from hardware.orbbec_sdk import OrbbecLib

__all__ = [
    'DEFAULT_SDK_DIR',
    'DepthError',
    'OrbbecLib',
    'DepthCamera',
    'encode_rgb_bmp',
    'measure_depth_point',
]
