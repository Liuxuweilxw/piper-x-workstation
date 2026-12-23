"""Unified domain exception hierarchy and precondition helpers."""
from __future__ import annotations


class StationError(Exception):
    """Base exception for all workstation domain and device errors."""


class Refused(StationError):
    """Command refused by a safety interlock, state precondition, or validation check."""


class DepthError(StationError):
    """Orbbec SDK, camera streaming, or depth measurement failure."""


class RecorderError(StationError):
    """Dataset recording, validation, or archive packaging failure."""


def require(ok: object, reason: str) -> None:
    """Raise ``Refused`` with ``reason`` when ``ok`` is falsy."""
    if not ok:
        raise Refused(reason)


__all__ = ['StationError', 'Refused', 'DepthError', 'RecorderError', 'require']
