"""Tabletop clearance checks and multi-stage collision-safe home planner."""
from __future__ import annotations

import math
from typing import Sequence

from core.config import HOME_POSE, LIMITS
from core.kinematics import fk_link_frames


def in_range(q: Sequence[float]) -> bool:
    """Return True iff every joint angle lies inside the PiPER X limits."""
    return all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS))


def fk_min_z(q_deg: Sequence[float], gripper_len: float = 0.145, gripper_rad: float = 0.045) -> float:
    """Minimum Z height (mm above base/tabletop) over elbow, forearm, wrist, flange, and gripper."""
    t_mat, link_z = fk_link_frames(q_deg)
    min_z = min(z * 1000.0 for z in link_z[2:]) if len(link_z) > 2 else 9999.0
    pz = t_mat[2][3]
    r20, r21, r22 = t_mat[2][0], t_mat[2][1], t_mat[2][2]
    tip_z = (pz + r22 * gripper_len) * 1000.0
    rad_z = gripper_rad * math.hypot(r20, r21) * 1000.0
    grip_min = tip_z - rad_z
    return grip_min if grip_min < min_z else min_z


def segment_min_z(qa: Sequence[float], qb: Sequence[float], steps: int = 16) -> tuple[float, float]:
    """Worst-case minimum Z (mm) along linear and equal-speed joint paths between ``qa`` and ``qb``."""
    max_d = max(abs(b - a) for a, b in zip(qa, qb))
    if max_d < 0.5:
        z = fk_min_z(qa)
        return z, z
    j1_moves = abs(qb[0] - qa[0]) > 2.0
    min_z = 9999.0
    j1_min_z = 9999.0
    for equal_speed in (True, False):
        for k in range(1, steps + 1):
            frac = k / steps
            if equal_speed:
                traveled = max_d * frac
                q = [
                    b if abs(b - a) <= traveled else a + math.copysign(traveled, b - a)
                    for a, b in zip(qa, qb)
                ]
            else:
                q = [a + (b - a) * frac for a, b in zip(qa, qb)]
            z = fk_min_z(q)
            if z < min_z:
                min_z = z
            if j1_moves and z < j1_min_z:
                j1_min_z = z
    return min_z, j1_min_z


def _dedup_waypoints(q0: Sequence[float], labeled_wps: Sequence[tuple[str, list[float]]]) -> list[tuple[str, list[float]]]:
    out: list[tuple[str, list[float]]] = []
    cur = list(q0)
    for label, wp in labeled_wps:
        if max(abs(a - b) for a, b in zip(cur, wp)) > 1.5 or wp == HOME_POSE:
            if not out or max(abs(a - b) for a, b in zip(out[-1][1], wp)) > 0.5:
                out.append((label, list(wp)))
                cur = wp
    if not out or out[-1][1] != HOME_POSE:
        out.append(('归零到位', HOME_POSE.copy()))
    return out


def plan_safe_home(q: Sequence[float]) -> tuple[list[tuple[str, list[float]]], float]:
    """Plan a tabletop-safe multi-stage retraction to ``HOME_POSE`` using PiPER X FK."""
    j1, j2, j3, j4, j5, j6 = q
    start_z = fk_min_z(q)
    if max(abs(x) for x in q) < 0.6:
        return [('归零到位', HOME_POSE.copy())], start_z

    tail: list[tuple[str, list[float]]] = []
    if abs(j1) > 5.0:
        tail.append(('高位回正底座', [0.0, 45.0, -55.0, 0.0, 0.0, 0.0]))
    tail.extend([
        ('沿安全高度折回', [0.0, 22.0, -25.0, 0.0, 0.0, 0.0]),
        ('归零到位', HOME_POSE.copy()),
    ])
    high = ('高位收拢', [j1, 55.0, -65.0, -10.0, 0.0, 0.0])
    j4_fold = 85.0 if j4 >= 0 else -85.0
    j5_side = 85.0 if j5 >= 0 else -85.0

    candidates: list[list[tuple[str, list[float]]]] = []
    if abs(j1) <= 15.0 and j2 <= 30.0 and j3 >= -35.0:
        candidates.append([('归零到位', HOME_POSE.copy())])
        candidates.append([('抬腕避障', [j1, max(j2, 0.0), min(j3, 0.0), 0.0, 0.0, 0.0]), ('归零到位', HOME_POSE.copy())])
        candidates.append([('抬臂避障', [j1, max(j2, 18.0), min(j3, -22.0), -10.0, 0.0, 0.0]), ('归零到位', HOME_POSE.copy())])

    candidates.append([high] + tail)
    candidates.append([('原地抬腕', [j1, j2, j3, -25.0, j5, j6]), high] + tail)
    candidates.append([('原地抬肘', [j1, j2, min(j3, -85.0), -20.0, j5, j6]), high] + tail)
    candidates.append([
        ('抬肩避障', [j1, 80.0, j3, min(j4, -20.0), j5, j6]),
        ('抬肘收拢', [j1, 70.0, -80.0, -15.0, 0.0, 0.0]),
        high,
    ] + tail)
    candidates.append([
        ('抬肩避障', [j1, 80.0, j3, j4_fold, j5, j6]),
        ('抬肘收拢', [j1, 70.0, -80.0, -15.0, 0.0, 0.0]),
        high,
    ] + tail)
    candidates.append([('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4_fold, j5, j6]), high] + tail)
    candidates.append([
        ('侧腕避障', [j1, j2, j3, j4, j5_side, j6]),
        ('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4, j5_side, j6]),
        high,
    ] + tail)
    candidates.append([
        ('侧腕抬臂', [j1, j2, j3, j4_fold, j5_side, j6]),
        ('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4_fold, j5_side, j6]),
        high,
    ] + tail)

    best: tuple[list[tuple[str, list[float]]], float] | None = None
    best_score: tuple[float, ...] | None = None
    for raw in candidates:
        lwps = _dedup_waypoints(q, raw)
        cur = list(q)
        min_z = start_z
        j1_min = 9999.0
        for _, wp in lwps:
            mz, jz = segment_min_z(cur, wp)
            if mz < min_z:
                min_z = mz
            if jz < j1_min:
                j1_min = jz
            cur = wp
        safe_z = min(min_z, start_z, 160.0)
        j1_ok = 1.0 if (abs(j1) <= 15.0 or j1_min >= 160.0) else 0.0
        score = (float(round(safe_z / 5.0)), j1_ok, min(min_z, 160.0), float(-len(lwps)))
        if best_score is None or score > best_score:
            best_score = score
            best = (lwps, min_z)
    assert best is not None
    return best


__all__ = ['in_range', 'fk_min_z', 'segment_min_z', 'plan_safe_home']
