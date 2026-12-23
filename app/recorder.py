"""Backward-compatible facade re-exporting dataset recorder and lossless encoders."""
from __future__ import annotations

from core.config import DEFAULT_DATASETS_DIR
from core.errors import RecorderError
from services.recorder import DatasetRecorder, encode_depth_ply, encode_gray_png

__all__ = [
    'DEFAULT_DATASETS_DIR',
    'RecorderError',
    'encode_gray_png',
    'encode_depth_ply',
    'DatasetRecorder',
]
