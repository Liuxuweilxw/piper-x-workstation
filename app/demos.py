"""Built-in safe demonstration trajectories and exact PiPER X TCP fixed-point IK."""
import math
from functools import lru_cache

# Official PiPER X MDH parameters (d, a, alpha, theta_offset) in meters / radians.
PIPER_X_MDH = (
    (0.123, 0.0, 0.0, 3.141592653589793),
    (0.0, 0.0, 1.5707963267948966, 0.13578661580515886),
    (0.0, 0.28502999999999995, 0.0, 2.8380798966679794),
    (0.0, 0.27364, 0.0, 0.08063421144213803),
    (0.0, 0.07465999999999999, -1.5707963267948966, 1.5707963267948966),
    (0.03526, 0.0, 1.5707963267948966, 0.0),
)

_IK_LIMITS = [(-140.0, 140.0), (10.0, 160.0), (-155.0, -10.0), (-82.0, 82.0), (-82.0, 82.0), (-155.0, 155.0)]
CHICKEN_CENTER = [0.0, 68.0, -78.0, 8.0, 0.0, 0.0]
GRIPPER_TIP_LEN = 0.135  # 135 mm from flange to closed gripper fingertip


def _fk_T(q_deg):
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for (d, a, alpha, off), qd in zip(PIPER_X_MDH, q_deg):
        th = math.radians(qd) + off
        ct, st = math.cos(th), math.sin(th)
        ca, sa = math.cos(alpha), math.sin(alpha)
        M = (
            (ct, -st, 0.0, a),
            (st * ca, ct * ca, -sa, -sa * d),
            (st * sa, ct * sa, ca, ca * d),
            (0.0, 0.0, 0.0, 1.0),
        )
        T = [[sum(T[i][k] * M[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
    return T


def fk_pose_mm_deg(q_deg):
    """Compute flange pose [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] for PiPER X."""
    if not q_deg or len(q_deg) < 6:
        return None
    T = _fk_T(q_deg[:6])
    x = T[0][3] * 1000.0
    y = T[1][3] * 1000.0
    z = T[2][3] * 1000.0
    sy = math.hypot(T[0][0], T[1][0])
    if sy > 1e-6:
        rx = math.atan2(T[2][1], T[2][2])
        ry = math.atan2(-T[2][0], sy)
        rz = math.atan2(T[1][0], T[0][0])
    else:
        rx = math.atan2(-T[1][2], T[1][1])
        ry = math.atan2(-T[2][0], sy)
        rz = 0.0
    return [
        round(x, 1), round(y, 1), round(z, 1),
        round(math.degrees(rx), 1), round(math.degrees(ry), 1), round(math.degrees(rz), 1),
    ]


_PIPER_X_LIMITS = [(-150.0, 150.0), (0.0, 180.0), (-170.0, 0.0), (-89.0, 89.0), (-89.0, 89.0), (-165.0, 165.0)]


def _rpy_to_mat3(rx_deg, ry_deg, rz_deg):
    """Build rotation matrix Rz(rz) * Ry(ry) * Rx(rx), exact inverse of fk_pose_mm_deg."""
    cr, sr = math.cos(math.radians(rx_deg)), math.sin(math.radians(rx_deg))
    cp, sp = math.cos(math.radians(ry_deg)), math.sin(math.radians(ry_deg))
    cy, sy = math.cos(math.radians(rz_deg)), math.sin(math.radians(rz_deg))
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _mat3_to_rpy_deg(R):
    sy = math.hypot(R[0][0], R[1][0])
    if sy > 1e-6:
        rx = math.atan2(R[2][1], R[2][2])
        ry = math.atan2(-R[2][0], sy)
        rz = math.atan2(R[1][0], R[0][0])
    else:
        rx = math.atan2(-R[1][2], R[1][1])
        ry = math.atan2(-R[2][0], sy)
        rz = 0.0
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


def fk_tcp_pose_mm_deg(q_deg, tip_len=GRIPPER_TIP_LEN):
    """Compute TCP pose [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg] shifted by tip_len along +Z6."""
    if not q_deg or len(q_deg) < 6:
        return None
    T = _fk_T(q_deg[:6])
    x = (T[0][3] + T[0][2] * tip_len) * 1000.0
    y = (T[1][3] + T[1][2] * tip_len) * 1000.0
    z = (T[2][3] + T[2][2] * tip_len) * 1000.0
    rx, ry, rz = _mat3_to_rpy_deg([row[:3] for row in T[:3]])
    return [round(x, 1), round(y, 1), round(z, 1), round(rx, 1), round(ry, 1), round(rz, 1)]


def solve_pose_ik(q_init, target_pose=None, delta=None, ref='tcp', limits=None, max_jump_deg=65.0):
    """Solve 6-DOF PiPER X IK using damped-least-squares Levenberg-Marquardt."""
    if not q_init or len(q_init) < 6:
        return {'ok': False, 'q': None, 'pose': None, 'error': '当前关节角无效。'}
    tip_len = GRIPPER_TIP_LEN if ref == 'tcp' else 0.0
    lim = limits if (limits and len(limits) >= 6) else _PIPER_X_LIMITS
    q0 = [float(v) for v in q_init[:6]]
    T0 = _fk_T(q0)
    R0 = [row[:3] for row in T0[:3]]
    P0 = [T0[i][3] + T0[i][2] * tip_len for i in range(3)]

    if target_pose is not None:
        P_des = [float(target_pose[0]) / 1000.0, float(target_pose[1]) / 1000.0, float(target_pose[2]) / 1000.0]
        R_des = _rpy_to_mat3(float(target_pose[3]), float(target_pose[4]), float(target_pose[5]))
    elif delta is not None:
        P_des = [P0[i] + float(delta[i]) / 1000.0 for i in range(3)]
        R_delta = _rpy_to_mat3(float(delta[3]), float(delta[4]), float(delta[5]))
        R_des = _mat3mul(R_delta, R0)
    else:
        return {'ok': False, 'q': None, 'pose': None, 'error': '未提供目标位姿或增量。'}

    def eval_err(qv):
        T = _fk_T(qv)
        R = [row[:3] for row in T[:3]]
        P = [T[i][3] + T[i][2] * tip_len for i in range(3)]
        ep = [P_des[i] - P[i] for i in range(3)]
        er = _rot_err(R, R_des)
        err = ep + er
        cost = sum(v * v for v in err)
        return T, R, P, ep, er, err, cost

    q = list(q0)
    eps = 1e-3
    d_rad = math.radians(eps)
    lam2 = 1e-4
    T, R, P, ep, er, err, cur_cost = eval_err(q)

    for _ in range(60):
        pos_err = math.hypot(*ep)
        rot_ang = _rot_angle_rad(R, R_des)
        if pos_err < 1e-4 and rot_ang < 5e-4:
            break
        J = [[0.0] * 6 for _ in range(6)]
        for j in range(6):
            q2 = list(q)
            q2[j] += eps
            T2 = _fk_T(q2)
            R2 = [row[:3] for row in T2[:3]]
            P2 = [T2[i][3] + T2[i][2] * tip_len for i in range(3)]
            dr = _rot_err(R, R2)
            for i in range(3):
                J[i][j] = (P2[i] - P[i]) / d_rad
                J[i + 3][j] = dr[i] / d_rad
        JTJ_base = [[sum(J[k][r] * J[k][c] for k in range(6)) for c in range(6)] for r in range(6)]
        JTe = [sum(J[k][r] * err[k] for k in range(6)) for r in range(6)]

        accepted = False
        for _try in range(4):
            JTJ = [[JTJ_base[r][c] + (lam2 if r == c else 0.0) for c in range(6)] for r in range(6)]
            dq = _solve_6x6(JTJ, JTe)
            q_try = [
                max(lim[j][0], min(lim[j][1], q[j] + max(-10.0, min(10.0, math.degrees(dq[j])))))
                for j in range(6)
            ]
            T2, R2, P2, ep2, er2, err2, cost2 = eval_err(q_try)
            if cost2 < cur_cost:
                q = q_try
                T, R, P, ep, er, err, cur_cost = T2, R2, P2, ep2, er2, err2, cost2
                lam2 = max(1e-6, lam2 * 0.5)
                accepted = True
                break
            lam2 = min(1.0, lam2 * 4.0)
        if not accepted and lam2 >= 0.99:
            break

    pos_err_mm = round(math.hypot(*ep) * 1000.0, 2)
    rot_err_deg = round(math.degrees(_rot_angle_rad(R, R_des)), 2)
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


def _wrap180_deg(deg):
    while deg < -180.0:
        deg += 360.0
    while deg > 180.0:
        deg -= 360.0
    return deg


def solve_pose_ik_best(
    q_cur,
    target_pose,
    ref='tcp',
    limits=None,
    max_jump_deg=150.0,
    max_wrist_jump_deg=110.0,
    try_rz_flip=False,
):
    """Multi-seed IK preferring minimal wrist twist (J5/J6) and symmetric parallel-jaw orientation."""
    if not q_cur or len(q_cur) < 6:
        return {'ok': False, 'q': None, 'pose': None, 'error': '当前关节角无效。'}
    lim = limits if (limits and len(limits) >= 6) else _PIPER_X_LIMITS
    q0 = [float(v) for v in q_cur[:6]]
    tx, ty = float(target_pose[0]), float(target_pose[1])
    j1_aim = math.degrees(math.atan2(ty, tx)) if math.hypot(tx, ty) > 20.0 else q0[0]

    def clamp_seed(sd):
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
        flipped[5] = _wrap180_deg(float(target_pose[5]) + 180.0)
        poses.append(flipped)

    best_sol = None
    best_score = None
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
                0 if wrist_jump <= max_wrist_jump_deg else 1,
                0 if jump_all <= max_jump_deg else 1,
                round(wrist_abs / 15.0),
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


def _rot_axis(axis, ang_rad):
    c, s = math.cos(ang_rad), math.sin(ang_rad)
    if axis == 'x':
        return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
    if axis == 'y':
        return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mat3mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _solve_6x6(A, b):
    n = 6
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        M[col], M[piv] = M[piv], M[col]
        denom = M[col][col]
        if abs(denom) < 1e-12:
            return [0.0] * n
        for r in range(col + 1, n):
            f = M[r][col] / denom
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][c] * x[c] for c in range(r + 1, n))) / M[r][r]
    return x


def _rot_err(R_cur, R_des):
    ex = ey = ez = 0.0
    for c in range(3):
        ax, ay, az = R_cur[0][c], R_cur[1][c], R_cur[2][c]
        bx, by, bz = R_des[0][c], R_des[1][c], R_des[2][c]
        ex += ay * bz - az * by
        ey += az * bx - ax * bz
        ez += ax * by - ay * bx
    return [0.5 * ex, 0.5 * ey, 0.5 * ez]


def _rot_angle_rad(R_cur, R_des):
    """Exact geodesic rotation angle in [0, pi] (never vanishes at 180 deg)."""
    tr = sum(R_cur[i][j] * R_des[i][j] for i in range(3) for j in range(3))
    c = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    return math.acos(c)


def _solve_tip_ik(q_init, tip_des, R_des, tip_len=GRIPPER_TIP_LEN, iters=32):
    q = list(q_init)
    eps = 1e-3
    d_rad = math.radians(eps)
    lam2 = 1e-4
    for _ in range(iters):
        T = _fk_T(q)
        R = [row[:3] for row in T[:3]]
        tip = [T[i][3] + T[i][2] * tip_len for i in range(3)]
        ep = [tip_des[i] - tip[i] for i in range(3)]
        er = _rot_err(R, R_des)
        err = ep + er
        if math.hypot(*ep) < 1e-4 and math.hypot(*er) < 5e-4:
            break
        J = [[0.0] * 6 for _ in range(6)]
        for j in range(6):
            q2 = list(q)
            q2[j] += eps
            T2 = _fk_T(q2)
            R2 = [row[:3] for row in T2[:3]]
            tip2 = [T2[i][3] + T2[i][2] * tip_len for i in range(3)]
            dr = _rot_err(R, R2)
            for i in range(3):
                J[i][j] = (tip2[i] - tip[i]) / d_rad
                J[i + 3][j] = dr[i] / d_rad
        JTJ = [[sum(J[k][r] * J[k][c] for k in range(6)) + (lam2 if r == c else 0.0)
                for c in range(6)] for r in range(6)]
        JTe = [sum(J[k][r] * err[k] for k in range(6)) for r in range(6)]
        dq = _solve_6x6(JTJ, JTe)
        for j in range(6):
            lo, hi = _IK_LIMITS[j]
            step = max(-8.0, min(8.0, math.degrees(dq[j])))
            q[j] = max(lo, min(hi, q[j] + step))
    return [round(v, 3) for v in q]


def build_wave_demo(speed=15):
    """Friendly elevated greeting wave (min_Z > 340 mm throughout)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('抬头就位', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('挥手左摆', [0.0, 55.0, -75.0, -15.0, -38.0, 22.0], 55.0, spd),
        ('挥手右摆', [0.0, 55.0, -75.0, -15.0, 38.0, -22.0], 55.0, spd),
        ('挥手左摆', [0.0, 55.0, -75.0, -15.0, -38.0, 22.0], 55.0, spd),
        ('挥手右摆', [0.0, 55.0, -75.0, -15.0, 38.0, -22.0], 55.0, spd),
        ('挥手回正', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('点头致意', [0.0, 55.0, -75.0, 10.0, 0.0, 0.0], 15.0, spd),
        ('抬头致意', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('收臂待命', [0.0, 45.0, -55.0, 0.0, 0.0, 0.0], 20.0, spd),
    ]


@lru_cache(maxsize=1)
def _chicken_head_poses():
    """Pre-compute exact fixed-gripper-tip orientation waypoints around CHICKEN_CENTER."""
    T0 = _fk_T(CHICKEN_CENTER)
    R0 = [row[:3] for row in T0[:3]]
    P_tip = [T0[i][3] + T0[i][2] * GRIPPER_TIP_LEN for i in range(3)]
    ori_seq = [
        ('就位中心', 0.0, 0.0, 0.0),
        ('抬头稳姿', -8.0, 0.0, 0.0),
        ('抬头稳姿', -16.0, 0.0, 0.0),
        ('俯仰过中', -8.0, 0.0, 0.0),
        ('俯仰过中', 0.0, 0.0, 0.0),
        ('低头稳姿', 8.0, 0.0, 0.0),
        ('低头稳姿', 16.0, 0.0, 0.0),
        ('回正中心', 8.0, 0.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('左看稳姿', 0.0, 9.0, 0.0),
        ('左看稳姿', 0.0, 18.0, 0.0),
        ('偏航过中', 0.0, 9.0, 0.0),
        ('偏航过中', 0.0, 0.0, 0.0),
        ('右看稳姿', 0.0, -9.0, 0.0),
        ('右看稳姿', 0.0, -18.0, 0.0),
        ('回正中心', 0.0, -9.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('切入环绕', 8.0, 0.0, 0.0),
    ]
    for k in range(13):
        ang = k * (2.0 * math.pi / 12.0)
        ori_seq.append((f'环绕稳姿 {k + 1}/13', 15.0 * math.cos(ang), 16.0 * math.sin(ang), 0.0))
    ori_seq.extend([
        ('回正中心', 8.0, 0.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('腕部旋正', 0.0, 0.0, 35.0),
        ('腕部旋反', 0.0, 0.0, -35.0),
        ('稳姿结束', 0.0, 0.0, 0.0),
    ])
    cur = list(CHICKEN_CENTER)
    out = []
    for label, pitch_d, yaw_d, roll_d in ori_seq:
        R_world = _mat3mul(_rot_axis('z', math.radians(yaw_d)), _rot_axis('y', math.radians(pitch_d)))
        R_des = _mat3mul(_mat3mul(R_world, R0), _rot_axis('z', math.radians(roll_d)))
        q_sol = _solve_tip_ik(cur, P_tip, R_des)
        out.append((label, tuple(q_sol)))
        cur = q_sol
    return tuple(out)


def build_chicken_head_demo(speed=15):
    """TCP fixed-point orientation stabilization ('chicken-head') with closed gripper pointer."""
    spd = int(max(5, min(25, speed)))
    return [(label, list(q), 0.0 if i == 0 else None, spd)
            for i, (label, q) in enumerate(_chicken_head_poses())]


def build_inspect_scan_demo(speed=15):
    """Elevated multi-angle workspace scan for vision / camera inspection (min_Z > 300 mm)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('抬臂观测位', [0.0, 50.0, -68.0, 10.0, 0.0, 0.0], 0.0, spd),
        ('左前方扫视', [38.0, 52.0, -70.0, 12.0, -14.0, 0.0], None, spd),
        ('左侧俯视', [38.0, 58.0, -78.0, 22.0, -8.0, 0.0], None, spd),
        ('居中俯视', [0.0, 56.0, -76.0, 20.0, 0.0, 0.0], None, spd),
        ('右前方扫视', [-38.0, 52.0, -70.0, 12.0, 14.0, 0.0], None, spd),
        ('右侧俯视', [-38.0, 58.0, -78.0, 22.0, 8.0, 0.0], None, spd),
        ('回归观测中心', [0.0, 48.0, -62.0, 8.0, 0.0, 0.0], None, spd),
    ]


def build_pick_place_demo(speed=15):
    """Elevated no-load pick-and-place rehearsal (safe tabletop clearance throughout)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('待命高位', [0.0, 50.0, -66.0, 8.0, 0.0, 0.0], 65.0, spd),
        ('左侧预抓取', [32.0, 54.0, -72.0, 12.0, 0.0, 0.0], 70.0, spd),
        ('下探取物模拟', [32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 70.0, spd),
        ('闭合夹爪', [32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 10.0, spd),
        ('垂直抬升', [32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 10.0, spd),
        ('平移至右侧', [-32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 10.0, spd),
        ('下探放置模拟', [-32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 10.0, spd),
        ('松开夹爪', [-32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 70.0, spd),
        ('抬升撤离', [-32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 40.0, spd),
        ('返回待命高位', [0.0, 46.0, -56.0, 0.0, 0.0, 0.0], 15.0, spd),
    ]


def build_wrist_dance_demo(speed=15):
    """Gentle 6-axis sweep to verify joint smoothness and cable slack after power-on."""
    spd = int(max(5, min(25, speed)))
    return [
        ('安全起始位', [0.0, 48.0, -64.0, 0.0, 0.0, 0.0], 25.0, spd),
        ('底座左转检查', [30.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('底座右转检查', [-30.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('回正底座', [0.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('肩肘轻展', [0.0, 60.0, -80.0, 0.0, 0.0, 0.0], None, spd),
        ('腕部俯仰', [0.0, 56.0, -76.0, -20.0, 0.0, 0.0], None, spd),
        ('腕部偏摆', [0.0, 56.0, -76.0, 0.0, 28.0, 0.0], None, spd),
        ('腕部反摆', [0.0, 56.0, -76.0, 0.0, -28.0, 0.0], None, spd),
        ('末端旋转正向', [0.0, 56.0, -76.0, 0.0, 0.0, 45.0], 60.0, spd),
        ('末端旋转反向', [0.0, 56.0, -76.0, 0.0, 0.0, -45.0], 10.0, spd),
        ('归位待命', [0.0, 45.0, -56.0, 0.0, 0.0, 0.0], 20.0, spd),
    ]


DEMO_CATALOG = [
    {
        'id': 'wave',
        'name': '挥手打招呼',
        'tag': '展示',
        'desc': '抬起至安全高位（离地 > 34 cm），张开夹爪左右挥手两次并点头致意。',
        'default_speed': 15,
    },
    {
        'id': 'chicken_head',
        'name': '鸡头防抖（定点稳姿）',
        'tag': '逆解',
        'desc': '锁定夹爪尖端空间坐标不动，6 轴联动完成俯仰、偏航、360° 环绕与腕部自转。',
        'default_speed': 15,
    },
    {
        'id': 'inspect_scan',
        'name': '视觉巡检扫描',
        'tag': '视觉',
        'desc': '高位平缓扫视左/中/右桌面视角，便于检查 Dabai 视野与手眼观测覆盖。',
        'default_speed': 15,
    },
    {
        'id': 'pick_place_demo',
        'name': '空载抓取放置演示',
        'tag': '流程',
        'desc': '高安全高度空载模拟左侧抓取、抬升、平移至右侧、放下并张开夹爪撤离。',
        'default_speed': 15,
    },
    {
        'id': 'wrist_dance',
        'name': '六轴舒展与腕部联检',
        'tag': '自检',
        'desc': '依次轻幅运动 J1–J6 与夹爪，检查线束余量、异响和各轴运动顺畅度。',
        'default_speed': 12,
    },
]

_DEMO_BUILDERS = {
    'wave': ('挥手打招呼', build_wave_demo),
    'chicken_head': ('鸡头防抖（定点稳姿）', build_chicken_head_demo),
    'inspect_scan': ('视觉巡检扫描', build_inspect_scan_demo),
    'pick_place_demo': ('空载抓取放置演示', build_pick_place_demo),
    'wrist_dance': ('六轴舒展与腕部联检', build_wrist_dance_demo),
}


def build_demo(name, speed=15):
    entry = _DEMO_BUILDERS.get(name)
    if not entry:
        return None, None
    title, fn = entry
    return title, fn(speed)
