"""Structured stdlib logging configuration for the workstation."""
from __future__ import annotations

import logging
import os
import sys

_CONFIGURED = False


def configure_logging(level: int | str | None = None) -> None:
    """Configure root workstation logger once without disturbing interactive stdin/stdout."""
    global _CONFIGURED
    if _CONFIGURED:
        return
    env_lvl = os.environ.get('PIPER_LOG_LEVEL', 'WARNING').upper()
    resolved = level if level is not None else getattr(logging, env_lvl, logging.WARNING)
    logger = logging.getLogger('piper_x')
    logger.setLevel(resolved)
    if not logger.handlers:
        handler = logging.StreamHandler(sys.stderr)
        handler.setFormatter(logging.Formatter('[%(asctime)s] %(levelname)s %(name)s: %(message)s', '%H:%M:%S'))
        logger.addHandler(handler)
    logger.propagate = False
    _CONFIGURED = True


def get_logger(name: str) -> logging.Logger:
    """Return a child logger under the ``piper_x`` namespace."""
    return logging.getLogger(f'piper_x.{name}')


__all__ = ['configure_logging', 'get_logger']
