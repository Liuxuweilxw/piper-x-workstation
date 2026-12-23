"""Pure-Python PiPER X forward kinematics, 3D rotation utilities, and damped-LM inverse kinematics."""
from __future__ import annotations

import math
from typing import Any, Sequence

from core.config import GRIPPER_TIP_LEN, LIMITS, PIPER_X_MDH

Mat3 = list[list[float]]
Mat4 = list[list[float]]

_TIP_IK_LIMITS: list[tuple[float, float]] = [
    (-140.0, 140.0),
    (10.0, 160.0),
    (-155.0, -10.0),
    (-82.0, 82.0),
    (-82.0, 82.0),
    (-155.0, 155.0),
]


def wrap180_deg(deg: float) -> float:
    """Normalize an angle in degrees to ``[-180, 180]``."""
    while deg < -180.0:
        deg += 360.0
    while deg > 180.0:
        deg -= 360.0
    return deg


def rot_axis(axis: str, ang_rad: float) -> tuple[tuple[float, float, float], ...]:
    """Return a 3x3 elementary rotation matrix around ``x``, ``y``, or ``z``."""
    c, s = math.cos(ang_rad), math.sin(ang_rad)
    if axis == 'x':
        return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
    if axis == 'y':
        return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def mat3_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> Mat3:
    """Multiply two 3x3 matrices."""
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat4_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> Mat4:
    """Multiply two 4x4 homogeneous transform matrices."""
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rpy_to_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> Mat3:
    """Build rotation matrix ``Rz(rz) * Ry(ry) * Rx(rx)``, exact inverse of ``matrix_to_rpy_deg``."""
    cr, sr = math.cos(math.radians(rx_deg)), math.sin(math.radians(rx_deg))
    cp, sp = math.cos(math.radians(ry_deg)), math.sin(math.radians(ry_deg))
    cy, sy = math.cos(math.radians(rz_deg)), math.sin(math.radians(rz_deg))
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def matrix_to_rpy_deg(r: Sequence[Sequence[float]]) -> tuple[float, float, float]:
    """Extract intrinsic ZYX / extrinsic XYZ roll-pitch-yaw angles (degrees) from a 3x3 rotation matrix."""
    sy = math.hypot(r[0][0], r[1][0])
    if sy > 1e-6:
        rx = math.atan2(r[2][1], r[2][2])
        ry = math.atan2(-r[2][0], sy)
        rz = math.atan2(r[1][0], r[0][0])
    else:
        rx = math.atan2(-r[1][2], r[1][1])
        ry = math.atan2(-r[2][0], sy)
        rz = 0.0
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def rot_error_vec(r_cur: Sequence[Sequence[float]], r_des: Sequence[Sequence[float]]) -> list[float]:
    """Axis-angle orientation residual vector ``0.5 * sum_c (R_cur[:,c] x R_des[:,c])``."""
    ex = ey = ez = 0.0
    for c in range(3):
        ax, ay, az = r_cur[0][c], r_cur[1][c], r_cur[2][c]
        bx, by, bz = r_des[0][c], r_des[1][c], r_des[2][c]
        ex += ay * bz - az * by
        ey += az * bx - ax * bz
        ez += ax * by - ay * bx
    return [0.5 * ex, 0.5 * ey, 0.5 * ez]


def rot_angle_rad(r_cur: Sequence[Sequence[float]], r_des: Sequence[Sequence[float]]) -> float:
    """Exact geodesic rotation angle in ``[0, pi]`` (never vanishes at 180 deg)."""
    tr = sum(r_cur[i][j] * r_des[i][j] for i in range(3) for j in range(3))
    c = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    return math.acos(c)


def fk_link_frames(q_deg: Sequence[float]) -> tuple[Mat4, list[float]]:
    """Compute PiPER X flange transform ``T_base_flange`` and Z height (m) of each link frame."""
    r00 = r11 = r22 = 1.0
    r01 = r02 = r10 = r12 = r20 = r21 = 0.0
    px = py = pz = 0.0
    link_z: list[float] = []
    for (d, a, alpha, off), qd in zip(PIPER_X_MDH, q_deg):
        th = math.radians(qd) + off
        ct, st = math.cos(th), math.sin(th)
        ca, sa = math.cos(alpha), math.sin(alpha)
        m00, m01, m02, m03 = ct, -st, 0.0, a
        m10, m11, m12, m13 = st * ca, ct * ca, -sa, -sa * d
        m20, m21, m22, m23 = st * sa, ct * sa, ca, ca * d
        npx = r00 * m03 + r01 * m13 + r02 * m23 + px
        npy = r10 * m03 + r11 * m13 + r12 * m23 + py
        npz = r20 * m03 + r21 * m13 + r22 * m23 + pz
        r00, r01, r02 = (
            r00 * m00 + r01 * m10 + r02 * m20,
            r00 * m01 + r01 * m11 + r02 * m21,
            r00 * m02 + r01 * m12 + r02 * m22,
        )
        r10, r11, r12 = (
            r10 * m00 + r11 * m10 + r12 * m20,
            r10 * m01 + r11 * m11 + r12 * m21,
            r10 * m02 + r11 * m12 + r12 * m22,
        )
        r20, r21, r22 = (
            r20 * m00 + r21 * m10 + r22 * m20,
            r20 * m01 + r21 * m11 + r22 * m21,
            r20 * m02 + r21 * m12 + r22 * m22,
        )
        px, py, pz = npx, npy, npz
        link_z.append(pz)
    t_mat: Mat4 = [
        [r00, r01, r02, px],
        [r10, r11, r12, py],
        [r20, r21, r22, pz],
        [0.0, 0.0, 0.0, 1.0],
    ]
    return t_mat, link_z


def fk_transform(q_deg: Sequence[float]) -> Mat4:
    """Compute PiPER X 4x4 homogeneous flange transform ``T_base_flange`` (meters)."""
    t_mat, _ = fk_link_frames(q_deg)
    return t_mat


def fk_pose_mm_deg(q_deg: Sequence[float] | None) -> list[float] | None:
    """Compute flange pose ``[x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`` for PiPER X."""
    if not q_deg or len(q_deg) < 6:
        return None
    t_mat = fk_transform(q_deg[:6])
    rx, ry, rz = matrix_to_rpy_deg([row[:3] for row in t_mat[:3]])
    return [
        round(t_mat[0][3] * 1000.0, 1),
        round(t_mat[1][3] * 1000.0, 1),
        round(t_mat[2][3] * 1000.0, 1),
        round(rx, 1),
        round(ry, 1),
        round(rz, 1),
    ]


def fk_tcp_pose_mm_deg(q_deg: Sequence[float] | None, tip_len: float = GRIPPER_TIP_LEN) -> list[float] | None:
    """Compute TCP pose ``[x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`` shifted by ``tip_len`` along +Z6."""
    if not q_deg or len(q_deg) < 6:
        return None
    t_mat = fk_transform(q_deg[:6])
    x = (t_mat[0][3] + t_mat[0][2] * tip_len) * 1000.0
    y = (t_mat[1][3] + t_mat[1][2] * tip_len) * 1000.0
    z = (t_mat[2][3] + t_mat[2][2] * tip_len) * 1000.0
    rx, ry, rz = matrix_to_rpy_deg([row[:3] for row in t_mat[:3]])
    return [round(x, 1), round(y, 1), round(z, 1), round(rx, 1), round(ry, 1), round(rz, 1)]


def _solve_6x6(a: Sequence[Sequence[float]], b: Sequence[float]) -> list[float]:
    n = 6
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        m[col], m[piv] = m[piv], m[col]
        denom = m[col][col]
        if abs(denom) < 1e-12:
            return [0.0] * n
        for r in range(col + 1, n):
            f = m[r][col] / denom
            for c in range(col, n + 1):
                m[r][c] -= f * m[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][c] * x[c] for c in range(r + 1, n))) / m[r][r]
    return x


def solve_pose_ik(
    q_init: Sequence[float] | None,
    target_pose: Sequence[float] | None = None,
    delta: Sequence[float] | None = None,
    ref: str = 'tcp',
    limits: Sequence[tuple[float, float]] | None = None,
    max_jump_deg: float = 65.0,
) -> dict[str, Any]:
    """Solve 6-DOF PiPER X IK using damped-least-squares Levenberg-Marquardt."""
    if not q_init or len(q_init) < 6:
        return {'ok': False, 'q': None, 'pose': None, 'error': '当前关节角无效。'}
    tip_len = GRIPPER_TIP_LEN if ref == 'tcp' else 0.0
    lim = limits if (limits and len(limits) >= 6) else LIMITS
    q0 = [float(v) for v in q_init[:6]]
    t0 = fk_transform(q0)
    r0 = [row[:3] for row in t0[:3]]
    p0 = [t0[i][3] + t0[i][2] * tip_len for i in range(3)]

    if target_pose is not None:
        p_des = [float(target_pose[0]) / 1000.0, float(target_pose[1]) / 1000.0, float(target_pose[2]) / 1000.0]
        r_des = rpy_to_matrix(float(target_pose[3]), float(target_pose[4]), float(target_pose[5]))
    elif delta is not None:
        p_des = [p0[i] + float(delta[i]) / 1000.0 for i in range(3)]
        r_delta = rpy_to_matrix(float(delta[3]), float(delta[4]), float(delta[5]))
        r_des = mat3_mul(r_delta, r0)
    else:
        return {'ok': False, 'q': None, 'pose': None, 'error': '未提供目标位姿或增量。'}

    def eval_err(qv: list[float]):
        t_cur = fk_transform(qv)
        r_cur = [row[:3] for row in t_cur[:3]]
        p_cur = [t_cur[i][3] + t_cur[i][2] * tip_len for i in range(3)]
        ep = [p_des[i] - p_cur[i] for i in range(3)]
        er = rot_error_vec(r_cur, r_des)
        err = ep + er
        cost = sum(v * v for v in err)
        return t_cur, r_cur, p_cur, ep, er, err, cost

    q = list(q0)
    eps = 1e-3
    d_rad = math.radians(eps)
    lam2 = 1e-4
    _, r_cur, p_cur, ep, _, err, cur_cost = eval_err(q)

    for _ in range(60):
        pos_err = math.hypot(*ep)
        rot_ang = rot_angle_rad(r_cur, r_des)
        if pos_err < 1e-4 and rot_ang < 5e-4:
            break
        jac = [[0.0] * 6 for _ in range(6)]
        for j in range(6):
            q2 = list(q)
            q2[j] += eps
            t2 = fk_transform(q2)
            r2 = [row[:3] for row in t2[:3]]
            p2 = [t2[i][3] + t2[i][2] * tip_len for i in range(3)]
            dr = rot_error_vec(r_cur, r2)
            for i in range(3):
                jac[i][j] = (p2[i] - p_cur[i]) / d_rad
                jac[i + 3][j] = dr[i] / d_rad
        jtj_base = [[sum(jac[k][r] * jac[k][c] for k in range(6)) for c in range(6)] for r in range(6)]
        jte = [sum(jac[k][r] * err[k] for k in range(6)) for r in range(6)]

        accepted = False
        for _try in range(4):
            jtj = [[jtj_base[r][c] + (lam2 if r == c else 0.0) for c in range(6)] for r in range(6)]
            dq = _solve_6x6(jtj, jte)
            q_try = [
                max(lim[j][0], min(lim[j][1], q[j] + max(-10.0, min(10.0, math.degrees(dq[j])))))
                for j in range(6)
            ]
            _, r2, p2, ep2, _, err2, cost2 = eval_err(q_try)
            if cost2 < cur_cost:
                q = q_try
                r_cur, p_cur, ep, err, cur_cost = r2, p2, ep2, err2, cost2
                lam2 = max(1e-6, lam2 * 0.5)
                accepted = True
                break
            lam2 = min(1.0, lam2 * 4.0)
        if not accepted and lam2 >= 0.99:
            break

    pos_err_mm = round(math.hypot(*ep) * 1000.0, 2)
    rot_err_deg = round(math.degrees(rot_angle_rad(r_cur, r_des)), 2)
    max_jump = round(max(abs(q[i] - q0[i]) for i in range(6)), 1)
    q_out = [round(v, 3) for v in q]
    pose_out = fk_tcp_pose_mm_deg(q_out, tip_len=tip_len)

    if pos_err_mm > 1.5 or rot_err_deg > 1.5:
        return {
            'ok': False,
            'q': q_out,
            'pose': pose_out,
            'pos_err_mm': pos_err_mm,
            'rot_err_deg': rot_err_deg,
            'max_jump_deg': max_jump,
            'error': f'目标位姿超出可达工作空间或接近奇异点（位置误差 {pos_err_mm} mm，姿态误差 {rot_err_deg}°）。',
        }
    if max_jump > max_jump_deg:
        return {
            'ok': False,
            'q': q_out,
            'pose': pose_out,
            'pos_err_mm': pos_err_mm,
            'rot_err_deg': rot_err_deg,
            'max_jump_deg': max_jump,
            'error': f'逆解关节跳变过大（{max_jump}°），已拦截以防突然翻腕，请分步接近。',
        }
    return {
        'ok': True,
        'q': q_out,
        'pose': pose_out,
        'pos_err_mm': pos_err_mm,
        'rot_err_deg': rot_err_deg,
        'max_jump_deg': max_jump,
        'error': '',
    }


def solve_pose_ik_best(
    q_cur: Sequence[float] | None,
    target_pose: Sequence[float],
    ref: str = 'tcp',
    limits: Sequence[tuple[float, float]] | None = None,
    max_jump_deg: float = 150.0,
    max_wrist_jump_deg: float = 110.0,
    try_rz_flip: bool = False,
) -> dict[str, Any]:
    """Multi-seed IK preferring minimal wrist twist (J5/J6) and symmetric parallel-jaw orientation."""
    if not q_cur or len(q_cur) < 6:
        return {'ok': False, 'q': None, 'pose': None, 'error': '当前关节角无效。'}
    lim = limits if (limits and len(limits) >= 6) else LIMITS
    q0 = [float(v) for v in q_cur[:6]]
    tx, ty = float(target_pose[0]), float(target_pose[1])
    j1_aim = math.degrees(math.atan2(ty, tx)) if math.hypot(tx, ty) > 20.0 else q0[0]

    def clamp_seed(sd: Sequence[float]) -> list[float]:
        return [max(lim[i][0], min(lim[i][1], float(sd[i]))) for i in range(6)]

    seeds = [
        clamp_seed(q0),
        clamp_seed([j1_aim, 80.0, -85.0, 65.0, 0.0, 0.0]),
        clamp_seed([j1_aim, 60.0, -75.0, 40.0, 0.0, 0.0]),
        clamp_seed([j1_aim, 100.0, -100.0, 60.0, 0.0, 0.0]),
        clamp_seed([j1_aim, 50.0, -68.0, 10.0, 0.0, 0.0]),
    ]
    poses = [list(target_pose)]
    if try_rz_flip:
        flipped = list(target_pose)
        flipped[5] = wrap180_deg(float(target_pose[5]) + 180.0)
        poses.append(flipped)

    best_sol: dict[str, Any] | None = None
    best_score: tuple[float, ...] | None = None
    last_err = ''
    for p_cand in poses:
        for sd in seeds:
            sol = solve_pose_ik(sd, target_pose=p_cand, ref=ref, limits=lim, max_jump_deg=360.0)
            if not sol['ok']:
                last_err = sol.get('error') or last_err
                continue
            qv = sol['q']
            jump_all = round(max(abs(qv[i] - q0[i]) for i in range(6)), 1)
            wrist_jump = round(max(abs(qv[4] - q0[4]), abs(qv[5] - q0[5])), 1)
            wrist_abs = abs(qv[4]) + abs(qv[5])
            score = (
                0.0 if wrist_jump <= max_wrist_jump_deg else 1.0,
                0.0 if jump_all <= max_jump_deg else 1.0,
                float(round(wrist_abs / 15.0)),
                wrist_jump,
                jump_all,
            )
            if best_score is None or score < best_score:
                best_score = score
                best_sol = dict(sol, max_jump_deg=jump_all, max_wrist_jump_deg=wrist_jump)

    if best_sol is None:
        return {'ok': False, 'q': None, 'pose': None, 'error': last_err or '目标位姿超出可达工作空间。'}
    if best_sol['max_wrist_jump_deg'] > max_wrist_jump_deg:
        return dict(
            best_sol,
            ok=False,
            error=f"腕部旋转跳变过大（J5/J6 跳变 {best_sol['max_wrist_jump_deg']}°），已拦截以防突然翻腕，请调整姿态或分步接近。",
        )
    if best_sol['max_jump_deg'] > max_jump_deg:
        return dict(
            best_sol,
            ok=False,
            error=f"逆解关节跳变过大（{best_sol['max_jump_deg']}°），请先将机械臂粗略转至目标方向后再规划。",
        )
    return best_sol


def solve_tip_ik(
    q_init: Sequence[float],
    tip_des: Sequence[float],
    r_des: Sequence[Sequence[float]],
    tip_len: float = GRIPPER_TIP_LEN,
    iters: int = 32,
) -> list[float]:
    """Fixed-tip damped-least-squares IK used for continuous TCP stabilization trajectories."""
    q = [float(v) for v in q_init]
    eps = 1e-3
    d_rad = math.radians(eps)
    lam2 = 1e-4
    for _ in range(iters):
        t_cur = fk_transform(q)
        r_cur = [row[:3] for row in t_cur[:3]]
        tip = [t_cur[i][3] + t_cur[i][2] * tip_len for i in range(3)]
        ep = [tip_des[i] - tip[i] for i in range(3)]
        er = rot_error_vec(r_cur, r_des)
        err = ep + er
        if math.hypot(*ep) < 1e-4 and rot_angle_rad(r_cur, r_des) < 5e-4:
            break
        jac = [[0.0] * 6 for _ in range(6)]
        for j in range(6):
            q2 = list(q)
            q2[j] += eps
            t2 = fk_transform(q2)
            r2 = [row[:3] for row in t2[:3]]
            tip2 = [t2[i][3] + t2[i][2] * tip_len for i in range(3)]
            dr = rot_error_vec(r_cur, r2)
            for i in range(3):
                jac[i][j] = (tip2[i] - tip[i]) / d_rad
                jac[i + 3][j] = dr[i] / d_rad
        jtj = [
            [sum(jac[k][r] * jac[k][c] for k in range(6)) + (lam2 if r == c else 0.0) for c in range(6)]
            for r in range(6)
        ]
        jte = [sum(jac[k][r] * err[k] for k in range(6)) for r in range(6)]
        dq = _solve_6x6(jtj, jte)
        for j in range(6):
            lo, hi = _TIP_IK_LIMITS[j]
            step = max(-8.0, min(8.0, math.degrees(dq[j])))
            q[j] = max(lo, min(hi, q[j] + step))
    return [round(v, 3) for v in q]


__all__ = [
    'PIPER_X_MDH',
    'GRIPPER_TIP_LEN',
    'wrap180_deg',
    'rot_axis',
    'mat3_mul',
    'mat4_mul',
    'rpy_to_matrix',
    'matrix_to_rpy_deg',
    'rot_error_vec',
    'rot_angle_rad',
    'fk_link_frames',
    'fk_transform',
    'fk_pose_mm_deg',
    'fk_tcp_pose_mm_deg',
    'solve_pose_ik',
    'solve_pose_ik_best',
    'solve_tip_ik',
]
