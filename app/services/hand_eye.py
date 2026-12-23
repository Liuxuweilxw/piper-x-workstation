"""Eye-in-Hand extrinsics persistence, Camera->Base 3D transforms, and vision grasp planning."""
from __future__ import annotations

import copy
import datetime
import json
import math
from pathlib import Path
from typing import Any, Sequence

from core.config import ARM_PROFILES, HAND_EYE_CONFIG_PATH, atomic_write_json
from core.kinematics import (
    fk_tcp_pose_mm_deg,
    fk_transform,
    mat3_mul,
    mat4_mul,
    matrix_to_rpy_deg,
    rpy_to_matrix,
    solve_pose_ik,
    solve_pose_ik_best,
    wrap180_deg,
)
from core.logging_setup import get_logger
from core.safety import fk_min_z, segment_min_z

logger = get_logger('services.hand_eye')

CONFIG_PATH: Path = HAND_EYE_CONFIG_PATH

DEFAULT_HAND_EYE: dict[str, Any] = {
    'mount': 'eye_in_hand',
    'flange_to_cam': {
        # Verified against PiPER X zero-pose flange axes (+X6 right, +Y6 down, +Z6 forward).
        'x_mm': 0.0,
        'y_mm': -65.0,
        'z_mm': 35.0,
        'rx_deg': -15.0,
        'ry_deg': 0.0,
        'rz_deg': 0.0,
    },
    'approach_offset_mm': 60.0,
    'grasp_z_offset_mm': 0.0,
    'min_target_z_mm': 25.0,
    'fov_h_deg': 67.0,
    'fov_v_deg': 42.0,
    'calibrated': False,
    'updated_at': '',
}


def _clamp(val: Any, lo: float, hi: float, default: float) -> float:
    if type(val) in (int, float) and math.isfinite(val):
        return round(max(lo, min(hi, float(val))), 2)
    return float(default)


def normalize_hand_eye(raw: Any = None) -> dict[str, Any]:
    """Validate and clamp a hand-eye configuration dictionary against safe bounds."""
    base = copy.deepcopy(DEFAULT_HAND_EYE)
    if not isinstance(raw, dict):
        return base
    fc_raw = raw.get('flange_to_cam')
    if isinstance(fc_raw, dict):
        fc = base['flange_to_cam']
        fc['x_mm'] = _clamp(fc_raw.get('x_mm'), -300.0, 300.0, fc['x_mm'])
        fc['y_mm'] = _clamp(fc_raw.get('y_mm'), -300.0, 300.0, fc['y_mm'])
        fc['z_mm'] = _clamp(fc_raw.get('z_mm'), -300.0, 300.0, fc['z_mm'])
        fc['rx_deg'] = _clamp(fc_raw.get('rx_deg'), -180.0, 180.0, fc['rx_deg'])
        fc['ry_deg'] = _clamp(fc_raw.get('ry_deg'), -180.0, 180.0, fc['ry_deg'])
        fc['rz_deg'] = _clamp(fc_raw.get('rz_deg'), -180.0, 180.0, fc['rz_deg'])
    base['approach_offset_mm'] = _clamp(raw.get('approach_offset_mm'), 20.0, 150.0, base['approach_offset_mm'])
    base['grasp_z_offset_mm'] = _clamp(raw.get('grasp_z_offset_mm'), -80.0, 80.0, base['grasp_z_offset_mm'])
    base['min_target_z_mm'] = _clamp(raw.get('min_target_z_mm'), 15.0, 200.0, base['min_target_z_mm'])
    base['fov_h_deg'] = _clamp(raw.get('fov_h_deg'), 20.0, 120.0, base['fov_h_deg'])
    base['fov_v_deg'] = _clamp(raw.get('fov_v_deg'), 20.0, 120.0, base['fov_v_deg'])
    base['calibrated'] = bool(raw.get('calibrated', False))
    base['updated_at'] = str(raw.get('updated_at') or '')[:32]
    return base


def load_hand_eye(path: Path | str | None = None) -> dict[str, Any]:
    """Load persisted hand-eye extrinsics from disk, falling back to safe defaults."""
    p = Path(path) if path is not None else CONFIG_PATH
    if not p.is_file():
        return normalize_hand_eye(DEFAULT_HAND_EYE)
    try:
        data = json.loads(p.read_text(encoding='utf-8'))
        return normalize_hand_eye(data)
    except Exception as exc:
        logger.warning('Failed to read %s (%s); using default hand-eye config.', p, exc)
        return normalize_hand_eye(DEFAULT_HAND_EYE)


def save_hand_eye(data: dict[str, Any], path: Path | str | None = None) -> dict[str, Any]:
    """Normalize and atomically persist hand-eye extrinsics to JSON."""
    cfg = normalize_hand_eye(data)
    cfg['updated_at'] = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    p = Path(path) if path is not None else CONFIG_PATH
    atomic_write_json(p, cfg)
    return cfg


def flange_to_cam_matrix(cfg: dict[str, Any] | None = None) -> list[list[float]]:
    """Build the 4x4 homogeneous transform ``T_flange_cam`` (meters)."""
    c = normalize_hand_eye(cfg) if cfg is not None else load_hand_eye()
    fc = c['flange_to_cam']
    r_fc = rpy_to_matrix(fc['rx_deg'], fc['ry_deg'], fc['rz_deg'])
    return [
        [r_fc[0][0], r_fc[0][1], r_fc[0][2], fc['x_mm'] / 1000.0],
        [r_fc[1][0], r_fc[1][1], r_fc[1][2], fc['y_mm'] / 1000.0],
        [r_fc[2][0], r_fc[2][1], r_fc[2][2], fc['z_mm'] / 1000.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def cam_to_base(
    q_deg: Sequence[float],
    cam_xyz_mm: Sequence[float],
    cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Transform a 3D point in camera optical frame (mm) into robot base frame (mm)."""
    if not (isinstance(q_deg, (list, tuple)) and len(q_deg) >= 6):
        raise ValueError('需要有效的 6 轴关节角度。')
    if not (
        isinstance(cam_xyz_mm, (list, tuple))
        and len(cam_xyz_mm) == 3
        and all(type(v) in (int, float) and math.isfinite(v) for v in cam_xyz_mm)
    ):
        raise ValueError('相机坐标需为 3 个有效数值 [X, Y, Z] mm。')
    t_bf = fk_transform(q_deg[:6])
    t_fc = flange_to_cam_matrix(cfg)
    t_bc = mat4_mul(t_bf, t_fc)
    px, py, pz = [float(v) / 1000.0 for v in cam_xyz_mm]
    bx = (t_bc[0][0] * px + t_bc[0][1] * py + t_bc[0][2] * pz + t_bc[0][3]) * 1000.0
    by = (t_bc[1][0] * px + t_bc[1][1] * py + t_bc[1][2] * pz + t_bc[1][3]) * 1000.0
    bz = (t_bc[2][0] * px + t_bc[2][1] * py + t_bc[2][2] * pz + t_bc[2][3]) * 1000.0
    return {
        'base_xyz_mm': [round(bx, 1), round(by, 1), round(bz, 1)],
        'cam_xyz_mm': [round(float(v), 1) for v in cam_xyz_mm],
        'cam_origin_base_mm': [round(t_bc[i][3] * 1000.0, 1) for i in range(3)],
        'distance_mm': round(math.hypot(px, py, pz) * 1000.0, 1),
    }


def calibrate_touch_offset(
    q_obs: Sequence[float] | None,
    cam_xyz_mm: Sequence[float] | None,
    q_touch: Sequence[float] | None,
    cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Single-point translation compensation using a physical fingertip touch reference."""
    c = normalize_hand_eye(cfg) if cfg is not None else load_hand_eye()
    if not (
        isinstance(q_obs, (list, tuple))
        and len(q_obs) >= 6
        and all(type(v) in (int, float) and math.isfinite(v) for v in q_obs[:6])
    ):
        return {'ok': False, 'error': '缺少观测时刻的有效 6 轴关节角度。'}
    if not (
        isinstance(q_touch, (list, tuple))
        and len(q_touch) >= 6
        and all(type(v) in (int, float) and math.isfinite(v) for v in q_touch[:6])
    ):
        return {'ok': False, 'error': '缺少触碰时刻的有效 6 轴关节角度。'}
    if not (
        isinstance(cam_xyz_mm, (list, tuple))
        and len(cam_xyz_mm) == 3
        and all(type(v) in (int, float) and math.isfinite(v) for v in cam_xyz_mm)
    ):
        return {'ok': False, 'error': '缺少有效的相机系目标 3D 坐标。'}

    actual_pose = fk_tcp_pose_mm_deg(q_touch[:6])
    assert actual_pose is not None
    p_actual_mm = actual_pose[:3]
    p_actual_m = [v / 1000.0 for v in p_actual_mm]

    before_base = cam_to_base(q_obs, cam_xyz_mm, c)['base_xyz_mm']
    before_err_mm = round(math.hypot(*(p_actual_mm[i] - before_base[i] for i in range(3))), 2)

    t_bf = fk_transform(q_obs[:6])
    diff_b = [p_actual_m[i] - t_bf[i][3] for i in range(3)]
    p_in_flange = [
        t_bf[0][col] * diff_b[0] + t_bf[1][col] * diff_b[1] + t_bf[2][col] * diff_b[2]
        for col in range(3)
    ]

    fc = c['flange_to_cam']
    r_fc = rpy_to_matrix(fc['rx_deg'], fc['ry_deg'], fc['rz_deg'])
    p_cam_m = [float(v) / 1000.0 for v in cam_xyz_mm]
    r_p_cam = [sum(r_fc[i][k] * p_cam_m[k] for k in range(3)) for i in range(3)]
    t_new_mm = [(p_in_flange[i] - r_p_cam[i]) * 1000.0 for i in range(3)]
    if max(abs(v) for v in t_new_mm) > 250.0:
        return {
            'ok': False,
            'before_err_mm': before_err_mm,
            'error': f'补偿平移超出合理范围 ({[round(v, 1) for v in t_new_mm]} mm)，请确认是否触碰的是同一个目标点。',
        }

    old_t = [fc['x_mm'], fc['y_mm'], fc['z_mm']]
    new_cfg = copy.deepcopy(c)
    new_cfg['flange_to_cam']['x_mm'] = round(t_new_mm[0], 2)
    new_cfg['flange_to_cam']['y_mm'] = round(t_new_mm[1], 2)
    new_cfg['flange_to_cam']['z_mm'] = round(t_new_mm[2], 2)
    new_cfg['calibrated'] = True
    new_cfg['updated_at'] = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    after_base = cam_to_base(q_obs, cam_xyz_mm, new_cfg)['base_xyz_mm']
    after_err_mm = round(math.hypot(*(p_actual_mm[i] - after_base[i] for i in range(3))), 2)
    delta_mm = [round(t_new_mm[i] - old_t[i], 2) for i in range(3)]
    return {
        'ok': True,
        'config': new_cfg,
        'before_err_mm': before_err_mm,
        'after_err_mm': after_err_mm,
        'delta_mm': delta_mm,
        'actual_base_mm': p_actual_mm,
    }


def _jacobi_eigen_3x3(sym: list[list[float]], iters: int = 32) -> tuple[list[float], list[list[float]]]:
    """Compute eigenvalues and orthonormal eigenvectors (columns) of a real symmetric 3x3 matrix."""
    a = [row[:] for row in sym]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(iters):
        p, q = 0, 1
        max_off = abs(a[0][1])
        for r, c in ((0, 2), (1, 2)):
            val = abs(a[r][c])
            if val > max_off:
                max_off = val
                p, q = r, c
        if max_off < 1e-15:
            break
        diff = a[q][q] - a[p][p]
        if abs(diff) < 1e-15:
            theta = math.pi * 0.25 if a[p][q] >= 0 else -math.pi * 0.25
        else:
            theta = 0.5 * math.atan2(2.0 * a[p][q], diff)
        cs, sn = math.cos(theta), math.sin(theta)
        for k in range(3):
            if k != p and k != q:
                akp, akq = a[k][p], a[k][q]
                a[k][p] = a[p][k] = cs * akp - sn * akq
                a[k][q] = a[q][k] = sn * akp + cs * akq
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = cs * cs * app - 2.0 * sn * cs * apq + sn * sn * aqq
        a[q][q] = sn * sn * app + 2.0 * sn * cs * apq + cs * cs * aqq
        a[p][q] = a[q][p] = 0.0
        for k in range(3):
            vkp, vkq = v[k][p], v[k][q]
            v[k][p] = cs * vkp - sn * vkq
            v[k][q] = sn * vkp + cs * vkq
    vals = [a[i][i] for i in range(3)]
    return vals, v


def _det3(m: Sequence[Sequence[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _kabsch_rotation(src_pts: Sequence[Sequence[float]], dst_pts: Sequence[Sequence[float]]) -> list[list[float]]:
    """Optimal proper rotation matrix R (det=+1) minimizing sum || R * src_i - dst_i ||^2."""
    # Cross-covariance H = sum dst_i * src_i^T
    h = [[0.0] * 3 for _ in range(3)]
    for s_pt, d_pt in zip(src_pts, dst_pts):
        for i in range(3):
            for j in range(3):
                h[i][j] += d_pt[i] * s_pt[j]
    # Eigen decomposition of H^T * H -> V, S^2
    ht = [[h[j][i] for j in range(3)] for i in range(3)]
    hth = mat3_mul(ht, h)
    eig_vals, v_mat = _jacobi_eigen_3x3(hth)
    order = sorted(range(3), key=lambda k: eig_vals[k], reverse=True)
    eig_vals = [max(0.0, eig_vals[k]) for k in order]
    v_cols = [[v_mat[r][k] for k in order] for r in range(3)]
    # Compute U columns u_k = (H * v_k) / sigma_k
    u_cols = [[0.0] * 3 for _ in range(3)]
    for k in range(3):
        vk = [v_cols[r][k] for r in range(3)]
        hv = [sum(h[r][c] * vk[c] for c in range(3)) for r in range(3)]
        norm = math.sqrt(sum(x * x for x in hv))
        if norm > 1e-12:
            for r in range(3):
                u_cols[r][k] = hv[r] / norm
        else:
            # Degenerate singular value: orthogonalize against existing columns
            other = [[u_cols[r][j] for r in range(3)] for j in range(k)]
            cand = [1.0 if r == k else 0.0 for r in range(3)]
            for o in other:
                dot = sum(cand[r] * o[r] for r in range(3))
                cand = [cand[r] - dot * o[r] for r in range(3)]
            n2 = math.sqrt(sum(x * x for x in cand)) or 1.0
            for r in range(3):
                u_cols[r][k] = cand[r] / n2
    if _det3(u_cols) * _det3(v_cols) < 0.0:
        for r in range(3):
            u_cols[r][2] = -u_cols[r][2]
    vt = [[v_cols[c][r] for c in range(3)] for r in range(3)]
    return mat3_mul(u_cols, vt)


def calibrate_multi_point(
    samples: Sequence[dict[str, Any]],
    cfg: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Multi-point (>=3) rigid registration (Kabsch SVD) solving both R_fc and t_fc in Flange frame."""
    c = normalize_hand_eye(cfg) if cfg is not None else load_hand_eye()
    if not isinstance(samples, (list, tuple)) or len(samples) < 3:
        return {'ok': False, 'error': '多点刚体标定至少需要 3 组对应观测点。'}

    cam_pts: list[list[float]] = []
    flange_pts: list[list[float]] = []
    before_errs: list[float] = []
    parsed: list[tuple[list[float], list[float], list[float]]] = []

    for idx, item in enumerate(samples):
        if not isinstance(item, dict):
            return {'ok': False, 'error': f'第 {idx + 1} 组标定数据格式无效。'}
        q_obs = item.get('q_obs')
        cam_xyz = item.get('cam_xyz_mm')
        q_touch = item.get('q_touch')
        if not (
            isinstance(q_obs, (list, tuple))
            and len(q_obs) >= 6
            and all(type(v) in (int, float) and math.isfinite(v) for v in q_obs[:6])
        ):
            return {'ok': False, 'error': f'第 {idx + 1} 组缺少有效的观测关节角 q_obs。'}
        if not (
            isinstance(q_touch, (list, tuple))
            and len(q_touch) >= 6
            and all(type(v) in (int, float) and math.isfinite(v) for v in q_touch[:6])
        ):
            return {'ok': False, 'error': f'第 {idx + 1} 组缺少有效的触碰关节角 q_touch。'}
        if not (
            isinstance(cam_xyz, (list, tuple))
            and len(cam_xyz) == 3
            and all(type(v) in (int, float) and math.isfinite(v) for v in cam_xyz)
        ):
            return {'ok': False, 'error': f'第 {idx + 1} 组缺少有效的相机系 3D 坐标。'}

        actual_pose = fk_tcp_pose_mm_deg(q_touch[:6])
        assert actual_pose is not None
        p_actual_mm = actual_pose[:3]
        p_actual_m = [v / 1000.0 for v in p_actual_mm]
        b_before = cam_to_base(q_obs, cam_xyz, c)['base_xyz_mm']
        before_errs.append(math.hypot(*(p_actual_mm[i] - b_before[i] for i in range(3))))

        t_bf = fk_transform(q_obs[:6])
        diff_b = [p_actual_m[i] - t_bf[i][3] for i in range(3)]
        p_flange = [
            t_bf[0][col] * diff_b[0] + t_bf[1][col] * diff_b[1] + t_bf[2][col] * diff_b[2]
            for col in range(3)
        ]
        cam_pts.append([float(v) / 1000.0 for v in cam_xyz])
        flange_pts.append(p_flange)
        parsed.append((list(q_obs[:6]), [float(v) for v in cam_xyz], p_actual_mm))

    n = float(len(cam_pts))
    c_mean = [sum(p[i] for p in cam_pts) / n for i in range(3)]
    f_mean = [sum(p[i] for p in flange_pts) / n for i in range(3)]
    c_centered = [[p[i] - c_mean[i] for i in range(3)] for p in cam_pts]
    f_centered = [[p[i] - f_mean[i] for i in range(3)] for p in flange_pts]

    r_fc = _kabsch_rotation(c_centered, f_centered)
    t_fc_m = [f_mean[i] - sum(r_fc[i][k] * c_mean[k] for k in range(3)) for i in range(3)]
    t_fc_mm = [v * 1000.0 for v in t_fc_m]
    if max(abs(v) for v in t_fc_mm) > 300.0:
        return {
            'ok': False,
            'error': f'标定平移超出合理范围 ({[round(v, 1) for v in t_fc_mm]} mm)，请检查各组点位是否对应同一物理目标。',
        }
    rx_deg, ry_deg, rz_deg = matrix_to_rpy_deg(r_fc)
    new_cfg = copy.deepcopy(c)
    new_cfg['flange_to_cam'] = {
        'x_mm': round(t_fc_mm[0], 2),
        'y_mm': round(t_fc_mm[1], 2),
        'z_mm': round(t_fc_mm[2], 2),
        'rx_deg': round(rx_deg, 2),
        'ry_deg': round(ry_deg, 2),
        'rz_deg': round(rz_deg, 2),
    }
    new_cfg['calibrated'] = True
    new_cfg['updated_at'] = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')

    after_errs = []
    for q_obs, cam_xyz, p_actual_mm in parsed:
        b_after = cam_to_base(q_obs, cam_xyz, new_cfg)['base_xyz_mm']
        after_errs.append(math.hypot(*(p_actual_mm[i] - b_after[i] for i in range(3))))

    return {
        'ok': True,
        'config': new_cfg,
        'sample_count': len(parsed),
        'before_rms_mm': round(math.sqrt(sum(e * e for e in before_errs) / n), 2),
        'after_rms_mm': round(math.sqrt(sum(e * e for e in after_errs) / n), 2),
        'per_point_err_mm': [round(e, 2) for e in after_errs],
    }


def _plan_single_attitude(
    cur_q: list[float],
    tx: float,
    ty: float,
    tz: float,
    c: dict[str, Any],
    mode: str,
    att: str,
    app_dist: float,
    gw: float,
    ow: float,
    spd: int,
    limits: Sequence[tuple[float, float]],
    floor_z: float,
) -> dict[str, Any]:
    if att == 'keep':
        cur_pose = fk_tcp_pose_mm_deg(cur_q)
        assert cur_pose is not None
        rpy_candidates = [cur_pose[3:6]]
    elif att == 'vertical':
        rz = round(wrap180_deg(math.degrees(math.atan2(ty, tx)) - 90.0), 1)
        rpy_candidates = [[180.0, 0.0, rz], [-165.0, 0.0, rz], [-150.0, 0.0, rz], [-135.0, 0.0, rz]]
    else:
        rz = round(wrap180_deg(math.degrees(math.atan2(ty, tx)) - 90.0), 1)
        rpy_candidates = [[-90.0, 0.0, rz], [-110.0, 0.0, rz]]

    grasp_xyz = [tx, ty, tz + c['grasp_z_offset_mm']]
    ik_app: dict[str, Any] | None = None
    approach_xyz = grasp_xyz
    rpy_des = rpy_candidates[0]
    for cand_rpy in rpy_candidates:
        if att == 'vertical':
            cand_app_xyz = [grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + app_dist]
        else:
            r_des = rpy_to_matrix(*cand_rpy)
            z_ax = [r_des[0][2], r_des[1][2], r_des[2][2]]
            cand_app_xyz = [grasp_xyz[i] - z_ax[i] * app_dist for i in range(3)]
            cand_app_xyz[2] = max(cand_app_xyz[2], grasp_xyz[2] + 20.0, 60.0)
        sol = solve_pose_ik_best(
            cur_q,
            target_pose=cand_app_xyz + cand_rpy,
            ref='tcp',
            limits=limits,
            max_jump_deg=150.0,
            max_wrist_jump_deg=110.0,
            try_rz_flip=(att != 'keep'),
        )
        if sol['ok']:
            ik_app = sol
            approach_xyz = cand_app_xyz
            rpy_des = cand_rpy
            break
        if ik_app is None:
            ik_app = sol
            approach_xyz = cand_app_xyz
            rpy_des = cand_rpy

    assert ik_app is not None
    if not ik_app['ok']:
        return {
            'ok': False,
            'mode': mode,
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'approach_pose': [round(v, 1) for v in approach_xyz + rpy_des],
            'error': '预对准点逆解失败：' + (ik_app.get('error') or '不可达'),
        }

    q_app = ik_app['q']
    app_pose_eff = ik_app.get('pose') or [round(v, 1) for v in approach_xyz + rpy_des]
    rpy_eff = app_pose_eff[3:6]

    jump_app = max(abs(a - b) for a, b in zip(cur_q, q_app))
    lead_steps: list[dict[str, Any]] = []
    if jump_app > 55.0:
        q_mid = [round(0.5 * (cur_q[i] + q_app[i]), 2) for i in range(6)]
        if fk_min_z(q_mid) < max(floor_z + 40.0, 120.0):
            q_mid[1] = max(limits[1][0], min(limits[1][1], min(q_mid[1], 65.0)))
            q_mid[2] = max(limits[2][0], min(limits[2][1], min(q_mid[2], -70.0)))
        mz1, _ = segment_min_z(cur_q, q_mid)
        mz2, _ = segment_min_z(q_mid, q_app)
        if min(mz1, mz2) >= floor_z:
            lead_steps.append({'name': '安全过渡中转', 'q': q_mid, 'width': None, 'speed': spd, 'dwell': 0.0})
            mz_app = min(mz1, mz2)
        else:
            mz_app, _ = segment_min_z(cur_q, q_app)
    else:
        mz_app, _ = segment_min_z(cur_q, q_app)

    if mz_app < floor_z:
        return {
            'ok': False,
            'mode': mode,
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'min_z_mm': round(mz_app, 1),
            'error': f'前往预对准点路径过低（最低 {mz_app:.0f} mm），存在刮擦桌面风险。',
        }

    if mode == 'approach':
        steps = lead_steps + [{'name': '视觉预对准', 'q': q_app, 'width': None, 'speed': spd, 'dwell': 0.0}]
        return {
            'ok': True,
            'mode': 'approach',
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'approach_pose': app_pose_eff,
            'q_preview': q_app,
            'steps': steps,
            'min_z_mm': round(mz_app, 1),
            'max_jump_deg': ik_app['max_jump_deg'],
            'max_wrist_jump_deg': ik_app.get('max_wrist_jump_deg', 0.0),
            'error': '',
        }

    ik_grasp = solve_pose_ik(q_app, target_pose=grasp_xyz + rpy_eff, ref='tcp', limits=limits, max_jump_deg=60.0)
    if not ik_grasp['ok']:
        return {
            'ok': False,
            'mode': 'pick',
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'approach_pose': app_pose_eff,
            'grasp_pose': [round(v, 1) for v in grasp_xyz + rpy_eff],
            'q_preview': q_app,
            'error': '抓取点逆解失败：' + (ik_grasp.get('error') or '不可达'),
        }

    lift_xyz = [grasp_xyz[0], grasp_xyz[1], grasp_xyz[2] + max(60.0, app_dist)]
    ik_lift = solve_pose_ik(ik_grasp['q'], target_pose=lift_xyz + rpy_eff, ref='tcp', limits=limits, max_jump_deg=60.0)
    if not ik_lift['ok']:
        return {
            'ok': False,
            'mode': 'pick',
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'approach_pose': app_pose_eff,
            'grasp_pose': [round(v, 1) for v in grasp_xyz + rpy_eff],
            'q_preview': ik_grasp['q'],
            'error': '抬升撤离点逆解失败：' + (ik_lift.get('error') or '不可达'),
        }

    mz_g, _ = segment_min_z(q_app, ik_grasp['q'])
    mz_l, _ = segment_min_z(ik_grasp['q'], ik_lift['q'])
    min_z_all = min(mz_app, mz_g, mz_l)
    if min_z_all < floor_z:
        return {
            'ok': False,
            'mode': 'pick',
            'attitude_used': att,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'min_z_mm': round(min_z_all, 1),
            'error': f'抓取路径最低离地 {min_z_all:.0f} mm，低于安全桌面阈值，已拦截。',
        }

    slow_spd = max(5, min(10, spd))
    steps = lead_steps + [
        {'name': '视觉预对准', 'q': q_app, 'width': ow, 'speed': spd, 'dwell': 0.2},
        {'name': '缓慢接近目标', 'q': ik_grasp['q'], 'width': ow, 'speed': slow_spd, 'dwell': 0.2},
        {'name': '闭合夹爪抓取', 'q': ik_grasp['q'], 'width': gw, 'speed': 5, 'dwell': 0.5},
        {'name': '垂直安全抬升', 'q': ik_lift['q'], 'width': gw, 'speed': spd, 'dwell': 0.0},
    ]
    return {
        'ok': True,
        'mode': 'pick',
        'attitude_used': att,
        'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
        'approach_pose': app_pose_eff,
        'grasp_pose': [round(v, 1) for v in grasp_xyz + rpy_eff],
        'q_preview': ik_grasp['q'],
        'steps': steps,
        'min_z_mm': round(min_z_all, 1),
        'max_jump_deg': round(max(ik_app['max_jump_deg'], ik_grasp['max_jump_deg'], ik_lift['max_jump_deg']), 1),
        'max_wrist_jump_deg': ik_app.get('max_wrist_jump_deg', 0.0),
        'error': '',
    }


def plan_vision_target(
    q_cur: Sequence[float] | None,
    target_base_mm: Sequence[float] | None,
    cfg: dict[str, Any] | None = None,
    mode: str = 'approach',
    attitude: str = 'auto',
    approach_mm: float | None = None,
    grasp_width_mm: float = 10.0,
    open_width_mm: float = 75.0,
    speed: float = 10,
) -> dict[str, Any]:
    """Read-only IK & tabletop-clearance planner for vision-guided approach or 4-stage pick."""
    c = normalize_hand_eye(cfg) if cfg is not None else load_hand_eye()
    if not (
        isinstance(q_cur, (list, tuple))
        and len(q_cur) >= 6
        and all(type(v) in (int, float) and math.isfinite(v) for v in q_cur[:6])
    ):
        return {'ok': False, 'error': '尚未读取到有效的 6 轴关节角度。'}
    if not (
        isinstance(target_base_mm, (list, tuple))
        and len(target_base_mm) == 3
        and all(type(v) in (int, float) and math.isfinite(v) for v in target_base_mm)
    ):
        return {'ok': False, 'error': '目标基座坐标无效。'}
    if mode not in ('approach', 'pick'):
        return {'ok': False, 'error': '规划模式无效。'}
    if attitude not in ('auto', 'keep', 'vertical', 'horizontal'):
        return {'ok': False, 'error': '抓取姿态模式无效。'}

    tx, ty, tz = [float(v) for v in target_base_mm]
    if tz < c['min_target_z_mm']:
        return {
            'ok': False,
            'target_base_mm': [round(tx, 1), round(ty, 1), round(tz, 1)],
            'error': f'目标高度 Z={tz:.1f} mm 低于安全桌面阈值 ({c["min_target_z_mm"]:.0f} mm)，已拦截。',
        }

    limits = ARM_PROFILES['piper_x']['limits']
    cur_q = [float(v) for v in q_cur[:6]]
    spd = int(max(5, min(20, speed)))
    gw = max(0.0, min(100.0, float(grasp_width_mm)))
    ow = max(0.0, min(100.0, float(open_width_mm)))
    app_dist = _clamp(approach_mm, 20.0, 150.0, c['approach_offset_mm'])
    floor_z = min(fk_min_z(cur_q) - 15.0, 20.0)

    candidates = ('vertical', 'keep', 'horizontal') if attitude == 'auto' else (attitude,)
    best_ok: dict[str, Any] | None = None
    best_score: tuple[float, ...] | None = None
    last_fail: dict[str, Any] | None = None
    for att in candidates:
        res = _plan_single_attitude(cur_q, tx, ty, tz, c, mode, att, app_dist, gw, ow, spd, limits, floor_z)
        if res['ok']:
            att_bias = 0.0 if (att == 'vertical' and tz < 220.0) else (0.0 if att == 'keep' else 1.0)
            sc = (float(round(res.get('max_wrist_jump_deg', 0.0) / 10.0)), att_bias, float(res.get('max_jump_deg', 0.0)))
            if best_score is None or sc < best_score:
                best_score = sc
                best_ok = res
        else:
            last_fail = res
    if best_ok is not None:
        return best_ok
    return last_fail or {'ok': False, 'error': '无法为该目标点规划安全轨迹。'}


__all__ = [
    'CONFIG_PATH',
    'DEFAULT_HAND_EYE',
    'normalize_hand_eye',
    'load_hand_eye',
    'save_hand_eye',
    'flange_to_cam_matrix',
    'cam_to_base',
    'calibrate_touch_offset',
    'calibrate_multi_point',
    'plan_vision_target',
]
