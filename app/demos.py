"""Backward-compatible facade re-exporting kinematics solvers and demo trajectories."""
from __future__ import annotations

from core.config import GRIPPER_TIP_LEN, PIPER_X_MDH
from core.kinematics import (
    fk_pose_mm_deg,
    fk_tcp_pose_mm_deg,
    fk_transform as _fk_T,
    matrix_to_rpy_deg as _mat3_to_rpy_deg,
    rot_angle_rad as _rot_angle_rad,
    rpy_to_matrix as _rpy_to_mat3,
    solve_pose_ik,
    solve_pose_ik_best,
)
from services.demos import (
    CHICKEN_CENTER,
    DEMO_CATALOG,
    build_chicken_head_demo,
    build_demo,
    build_inspect_scan_demo,
    build_pick_place_demo,
    build_wave_demo,
    build_wrist_dance_demo,
)

__all__ = [
    'PIPER_X_MDH',
    'GRIPPER_TIP_LEN',
    'CHICKEN_CENTER',
    'DEMO_CATALOG',
    '_fk_T',
    '_rpy_to_mat3',
    '_mat3_to_rpy_deg',
    '_rot_angle_rad',
    'fk_pose_mm_deg',
    'fk_tcp_pose_mm_deg',
    'solve_pose_ik',
    'solve_pose_ik_best',
    'build_wave_demo',
    'build_chicken_head_demo',
    'build_inspect_scan_demo',
    'build_pick_place_demo',
    'build_wrist_dance_demo',
    'build_demo',
]
