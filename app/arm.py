"""PiPER X single-arm adapter. Only explicit, bounded manual commands."""
import math
import sys
import time

from demos import (
    DEMO_CATALOG,
    PIPER_X_MDH,
    build_demo,
    fk_pose_mm_deg,
    fk_tcp_pose_mm_deg,
    solve_pose_ik,
)

LIMITS = [(-150, 150), (0, 180), (-170, 0), (-89, 89), (-89, 89), (-165, 165)]
INITIAL = [0, 36, -62, 0, 26, 0]
HOME_POSE = [0.0] * 6
HOME_SPEED = 10
PARK_POSE = [0.0, 0.0, 0.0, 34.0, 0.0, 0.0]
PARK_SPEED = 3

ARM_PROFILES = {
    'piper_x': {
        'id': 'piper_x',
        'name': 'PiPER X',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-89, 89), (-89, 89), (-165, 165)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper': {
        'id': 'piper',
        'name': 'PiPER',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-100, 100), (-70, 70), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper_h': {
        'id': 'piper_h',
        'name': 'PiPER H',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-135, 135), (-89.5, 89.5), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'piper_l': {
        'id': 'piper_l',
        'name': 'PiPER L',
        'dof': 6,
        'names': ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转'],
        'limits': [(-150, 150), (0, 180), (-170, 0), (-127, 127), (-89.5, 89.5), (-170, 170)],
        'gripper': True,
        'default_q': [0.0, 36.0, -62.0, 0.0, 26.0, 0.0],
    },
    'nero': {
        'id': 'nero',
        'name': 'NERO (7轴)',
        'dof': 7,
        'names': ['底座', '肩部', '大臂', '肘部', '前臂', '腕部', '末端'],
        'limits': [(-155, 155), (-100, 100), (-158, 158), (-58, 123), (-158, 158), (-42, 50), (-90, 90)],
        'gripper': True,
        'default_q': [0.0, 15.0, 0.0, 40.0, 0.0, 0.0, 0.0],
    },
}


def detect_arm_hardware(connected_hw=None, current_model='piper_x'):
    """Detect connected USB-to-CAN adapter and report active arm model & firmware."""
    profile = ARM_PROFILES.get(current_model, ARM_PROFILES['piper_x'])
    if connected_hw is not None:
        fw_info = dict(getattr(connected_hw, 'fw_info', {}) or {})
        return {
            'detected': True,
            'connected': True,
            'can_devices': [{'interface': 'agx_cando', 'channel': 0}],
            'model': profile['id'],
            'model_name': profile['name'],
            'family': fw_info.get('node_type') or 'Piper_',
            'fw': connected_hw.firmware,
            'fw_info': fw_info,
            'profiles': ARM_PROFILES,
            'note': '已通过 CAN 通道 0 读取真机固件信息；实物型号（PiPER / X / H / L）需结合外观与行程核对。',
        }
    devs = []
    err = ''
    if sys.platform == 'win32':
        try:
            import can
            devs = list(can.detect_available_configs('agx_cando') or [])
        except Exception as exc:
            err = str(exc)
    else:
        err = '仅支持在 Windows x64 检测 agx_cando 模块'
    return {
        'detected': bool(devs),
        'connected': False,
        'can_devices': devs,
        'model': profile['id'],
        'model_name': profile['name'],
        'suggested_model': 'piper_x',
        'fw': '',
        'fw_info': {},
        'profiles': ARM_PROFILES,
        'error': err,
        'note': (
            f'检测到 {len(devs)} 个原装 USB 转 CAN 模块；连接后可读取固件版本与硬件批次。'
            if devs else '未检测到原装 USB 转 CAN 模块，当前处于模拟模式。'
        ),
    }


def fk_min_z(q_deg, gripper_len=0.145, gripper_rad=0.045):
    """Minimum Z height (mm above base/tabletop) over elbow, forearm, wrist, flange, and gripper."""
    r00 = r11 = r22 = 1.0
    r01 = r02 = r10 = r12 = r20 = r21 = 0.0
    px = py = pz = 0.0
    min_z = 9999.0
    for idx, ((d, a, alpha, off), qd) in enumerate(zip(PIPER_X_MDH, q_deg)):
        th = math.radians(qd) + off
        ct, st = math.cos(th), math.sin(th)
        ca, sa = math.cos(alpha), math.sin(alpha)
        m00, m01, m02, m03 = ct, -st, 0.0, a
        m10, m11, m12, m13 = st * ca, ct * ca, -sa, -sa * d
        m20, m21, m22, m23 = st * sa, ct * sa, ca, ca * d
        npx = r00 * m03 + r01 * m13 + r02 * m23 + px
        npy = r10 * m03 + r11 * m13 + r12 * m23 + py
        npz = r20 * m03 + r21 * m13 + r22 * m23 + pz
        r00, r01, r02 = (r00 * m00 + r01 * m10 + r02 * m20,
                         r00 * m01 + r01 * m11 + r02 * m21,
                         r00 * m02 + r01 * m12 + r02 * m22)
        r10, r11, r12 = (r10 * m00 + r11 * m10 + r12 * m20,
                         r10 * m01 + r11 * m11 + r12 * m21,
                         r10 * m02 + r11 * m12 + r12 * m22)
        r20, r21, r22 = (r20 * m00 + r21 * m10 + r22 * m20,
                         r20 * m01 + r21 * m11 + r22 * m21,
                         r20 * m02 + r21 * m12 + r22 * m22)
        px, py, pz = npx, npy, npz
        if idx >= 2:
            z_mm = pz * 1000.0
            if z_mm < min_z:
                min_z = z_mm
    tip_z = (pz + r22 * gripper_len) * 1000.0
    rad_z = gripper_rad * math.hypot(r20, r21) * 1000.0
    grip_min = tip_z - rad_z
    return grip_min if grip_min < min_z else min_z


def _seg_min_z(qa, qb, steps=16):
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
                q = [b if abs(b - a) <= traveled else a + math.copysign(traveled, b - a)
                     for a, b in zip(qa, qb)]
            else:
                q = [a + (b - a) * frac for a, b in zip(qa, qb)]
            z = fk_min_z(q)
            if z < min_z:
                min_z = z
            if j1_moves and z < j1_min_z:
                j1_min_z = z
    return min_z, j1_min_z


def _dedup_waypoints(q0, labeled_wps):
    out = []
    cur = list(q0)
    for label, wp in labeled_wps:
        if max(abs(a - b) for a, b in zip(cur, wp)) > 1.5 or wp == HOME_POSE:
            if not out or max(abs(a - b) for a, b in zip(out[-1][1], wp)) > 0.5:
                out.append((label, list(wp)))
                cur = wp
    if not out or out[-1][1] != HOME_POSE:
        out.append(('归零到位', HOME_POSE.copy()))
    return out


def plan_safe_home(q):
    """Plan a tabletop-safe multi-stage retraction to HOME_POSE using PiPER X FK."""
    j1, j2, j3, j4, j5, j6 = q
    start_z = fk_min_z(q)
    if max(abs(x) for x in q) < 0.6:
        return [('归零到位', HOME_POSE.copy())], start_z

    tail = []
    if abs(j1) > 5.0:
        tail.append(('高位回正底座', [0.0, 45.0, -55.0, 0.0, 0.0, 0.0]))
    tail.extend([
        ('沿安全高度折回', [0.0, 22.0, -25.0, 0.0, 0.0, 0.0]),
        ('归零到位', HOME_POSE.copy()),
    ])
    high = ('高位收拢', [j1, 55.0, -65.0, -10.0, 0.0, 0.0])
    j4_fold = 85.0 if j4 >= 0 else -85.0
    j5_side = 85.0 if j5 >= 0 else -85.0

    candidates = []
    if abs(j1) <= 15.0 and j2 <= 30.0 and j3 >= -35.0:
        candidates.append([('归零到位', HOME_POSE.copy())])
        candidates.append([('抬腕避障', [j1, max(j2, 0.0), min(j3, 0.0), 0.0, 0.0, 0.0]), ('归零到位', HOME_POSE.copy())])
        candidates.append([('抬臂避障', [j1, max(j2, 18.0), min(j3, -22.0), -10.0, 0.0, 0.0]), ('归零到位', HOME_POSE.copy())])

    candidates.append([high] + tail)
    candidates.append([('原地抬腕', [j1, j2, j3, -25.0, j5, j6]), high] + tail)
    candidates.append([('原地抬肘', [j1, j2, min(j3, -85.0), -20.0, j5, j6]), high] + tail)
    candidates.append([('抬肩避障', [j1, 80.0, j3, min(j4, -20.0), j5, j6]),
                       ('抬肘收拢', [j1, 70.0, -80.0, -15.0, 0.0, 0.0]), high] + tail)
    candidates.append([('抬肩避障', [j1, 80.0, j3, j4_fold, j5, j6]),
                       ('抬肘收拢', [j1, 70.0, -80.0, -15.0, 0.0, 0.0]), high] + tail)
    candidates.append([('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4_fold, j5, j6]), high] + tail)
    candidates.append([('侧腕避障', [j1, j2, j3, j4, j5_side, j6]),
                       ('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4, j5_side, j6]), high] + tail)
    candidates.append([('侧腕抬臂', [j1, j2, j3, j4_fold, j5_side, j6]),
                       ('贴臂抬升', [j1, 25.0, min(j3, 0.0), j4_fold, j5_side, j6]), high] + tail)

    best = None
    best_score = None
    for raw in candidates:
        lwps = _dedup_waypoints(q, raw)
        cur = list(q)
        min_z = start_z
        j1_min = 9999.0
        for _, wp in lwps:
            mz, jz = _seg_min_z(cur, wp)
            if mz < min_z:
                min_z = mz
            if jz < j1_min:
                j1_min = jz
            cur = wp
        safe_z = min(min_z, start_z, 160.0)
        j1_ok = 1 if (abs(j1) <= 15.0 or j1_min >= 160.0) else 0
        score = (round(safe_z / 5.0), j1_ok, min(min_z, 160.0), -len(lwps))
        if best_score is None or score > best_score:
            best_score = score
            best = (lwps, min_z)
    return best


class Refused(Exception):
    pass


def require(ok, reason):
    if not ok:
        raise Refused(reason)


def fresh(frame):
    return frame is not None and -0.03 <= time.time() - frame.timestamp <= 0.35


def healthy(foc, extra):
    return not any(getattr(foc, k) for k in [
        'voltage_too_low', 'motor_overheating', 'driver_overcurrent',
        'driver_overheating', 'driver_error_status', *extra])


class Hardware:
    def __init__(self):
        self.robot = self.tool = None
        self.firmware = ''
        self.fw_info = {}
        self.model_id = 'piper_x'
        self._still_since = None

    def _joint_pairs(self):
        return [getattr(self.robot._parser, 'joint_' + k, None) for k in ('12', '34', '56')]

    def _query_version(self):
        r = self.robot
        # pyAgxArm drops firmware segments while its first FPS sample is zero.
        # Both the initial probe and the model-specific reopen start new counters.
        deadline = time.monotonic() + 1.8
        while r.get_fps() <= 0 and time.monotonic() < deadline:
            require(not r.has_comm_error(), 'CAN 接收异常。请检查模块和驱动。')
            time.sleep(.025)

        def diagnose(reason):
            axes = 2 * sum(fresh(m) for m in self._joint_pairs())
            status = fresh(r.get_arm_status())
            head = f'CAN 0 已打开 · 关节反馈 {axes}/6 · 状态帧{"正常" if status else "缺失"}。'
            if not axes and not status:
                hint = '请先用 ArmRobotUA 检查有无角度反馈。检查接线前请按手册停机断电。'
            else:
                hint = '请用 ArmRobotUA 核对关节角度和固件版本，暂勿使能或刷机。'
            raise Refused(head + reason + hint)

        if r.get_fps() <= 0:
            diagnose('未检测到持续的机械臂数据，未查询固件。')
        for attempt in range(2):
            require(not r.has_comm_error(), 'CAN 通信中断，请检查模块和驱动。')
            # Always start from a clean firmware buffer; a partial reply from a
            # prior attempt or startup noise must never contaminate a fresh query.
            old = getattr(r._parser, 'firmware_info', None)
            if old is not None:
                old.msg.clear()
            if attempt:
                ctx = getattr(r, '_ctx', None)
                stamps = getattr(ctx, '_req_stamp', None)
                if isinstance(stamps, dict):
                    stamps.pop('firmware_info', None)
                time.sleep(.017)
            try:
                info = r.get_firmware(timeout=1.6)
            except UnicodeDecodeError:
                diagnose('固件返回内容无法解析。')
            if info and info.get('software_version'):
                self.fw_info = {
                    k: (v.strip(' \x00') if isinstance(v, str) else v)
                    for k, v in info.items()
                }
                return info['software_version'].strip(' \x00')
        diagnose('两次查询均未读到完整固件版本。')

    def connect(self, model_id='piper_x'):
        require(sys.platform == 'win32', '真机需要在 Windows 10/11 x64 使用配套 USB 转 CAN 模块。')
        import can
        from pyAgxArm import (AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config,
                              resolve_firmware_profile)

        model_map = {
            'piper_x': ArmModel.PIPER_X,
            'piper': ArmModel.PIPER,
            'piper_h': ArmModel.PIPER_H,
            'piper_l': ArmModel.PIPER_L,
            'nero': ArmModel.NERO,
        }
        arm_model = model_map.get(model_id, ArmModel.PIPER_X)
        self.model_id = model_id if model_id in model_map else 'piper_x'

        devices = can.detect_available_configs('agx_cando')
        require(devices, '未检测到原装 USB 转 CAN。请检查数据线、Windows 驱动，并关闭其他上位机。')
        require(len(devices) == 1, '检测到多个 CAN 模块，请只保留 PiPER X 的原装模块。')

        def open_bus(profile):
            cfg = create_agx_arm_config(robot=arm_model, firmeware_version=profile,
                                        interface='agx_cando', channel='0', bitrate=1000000)
            self.robot = AgxArmFactory.create_arm(cfg)
            self.tool = self.robot.init_effector(self.robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
            self.robot.connect()

        open_bus(PiperFW.DEFAULT)
        self.firmware = self._query_version()
        try:
            profile = resolve_firmware_profile(arm_model, self.firmware)
        except ValueError as exc:
            raise Refused(f'固件版本格式不支持（{self.firmware!r}）。请用 ArmRobotUA 核对版本。') from exc
        if profile != PiperFW.DEFAULT:
            self.close()
            open_bus(profile)
            require(self._query_version() == self.firmware, '重连后设备固件不一致，已中止。')
        deadline = time.monotonic() + 1.5
        while True:
            try:
                return self.read()
            except Refused as exc:
                if time.monotonic() >= deadline or self.robot.has_comm_error():
                    raise Refused(f'已读到固件 {self.firmware}。{exc}') from exc
                time.sleep(.05)

    def close(self):
        if self.robot:
            self.robot.disconnect()
            self.robot = self.tool = None

    def read(self):
        r = self.robot
        require(not r.has_comm_error(), 'CAN 通信异常，请检查连接。')
        angles, status = r.get_joint_angles(), r.get_arm_status()
        # SDK aggregates three pairs using the last pair's timestamp only.
        pairs = self._joint_pairs()
        drivers = [r.get_driver_states(i) for i in range(1, 7)]
        require(all(map(fresh, [angles, status, *pairs, *drivers])),
                f'关节反馈 {2 * sum(map(fresh, pairs))}/6 · 驱动反馈 {sum(map(fresh, drivers))}/6 · '
                f'状态帧{"正常" if fresh(status) else "缺失"}。反馈不完整，请检查 CAN 和电源。')
        q = [math.degrees(a) for a in angles.msg]
        require(len(q) == 6 and all(math.isfinite(a) for a in q), '角度数据无效。')
        st = status.msg
        focs = [d.msg.foc_status for d in drivers]
        enabled = sum(bool(f.driver_enable_status) for f in focs)
        fault = ''
        recoverable = False
        if st.arm_status == 4 and not st.err_code and st.ctrl_mode in (0, 1) and st.teach_status == 0 and all(healthy(f, ['collision_status', 'stall_status']) for f in focs):
            fault = '目标或当前角度超出机械臂内部限位 (0x04)，请点击「使能并全部归零」或「全部归零」恢复。'
            recoverable = True
        elif st.arm_status or st.err_code:
            fault = f'机械臂状态 {st.arm_status:#04x}，故障位 {st.err_code:#06x}，请检查上位机。'
        elif st.ctrl_mode not in (0, 1) or st.teach_status != 0:
            fault = '请退出示教或联动模式，切回待机或 CAN 控制。'
        elif not all(healthy(f, ['collision_status', 'stall_status']) for f in focs):
            fault = '驱动保护或故障，请检查关节。'
        gr = self.tool.get_gripper_status()
        width = None
        if (fresh(gr) and gr.msg.mode == 'width' and math.isfinite(gr.msg.value)
                and -.02 <= gr.msg.value <= .12
                and healthy(gr.msg.foc_status, ['sensor_status'])):
            width = gr.msg.value * 1000
        vels = []
        driver_rows = []
        for i in range(1, 7):
            ms = r.get_motor_states(i)
            cur_val = None
            if fresh(ms):
                vels.append(abs(ms.msg.velocity))
                c_raw = getattr(ms.msg, 'current', None)
                if isinstance(c_raw, (int, float)) and math.isfinite(c_raw):
                    cur_val = round(float(c_raw), 2)
            dm = drivers[i - 1].msg
            foc = dm.foc_status
            volt_raw = getattr(dm, 'vol', getattr(dm, 'voltage', None))
            dtemp_raw = getattr(dm, 'foc_temp', getattr(dm, 'driver_temp', None))
            mtemp_raw = getattr(dm, 'motor_temp', None)
            driver_rows.append({
                'joint': i,
                'enabled': bool(foc.driver_enable_status),
                'voltage': round(float(volt_raw), 1) if isinstance(volt_raw, (int, float)) and math.isfinite(volt_raw) else None,
                'driver_temp': round(float(dtemp_raw), 1) if isinstance(dtemp_raw, (int, float)) and math.isfinite(dtemp_raw) else None,
                'motor_temp': round(float(mtemp_raw), 1) if isinstance(mtemp_raw, (int, float)) and math.isfinite(mtemp_raw) else None,
                'current': cur_val,
                'healthy': bool(healthy(foc, ['collision_status', 'stall_status'])),
            })
        flange_pose = None
        if hasattr(r, 'get_flange_pose'):
            try:
                fp = r.get_flange_pose()
                if fresh(fp) and fp.msg and len(fp.msg) == 6 and all(math.isfinite(v) for v in fp.msg):
                    flange_pose = [
                        round(fp.msg[0] * 1000.0, 1), round(fp.msg[1] * 1000.0, 1), round(fp.msg[2] * 1000.0, 1),
                        round(math.degrees(fp.msg[3]), 1), round(math.degrees(fp.msg[4]), 1), round(math.degrees(fp.msg[5]), 1),
                    ]
            except Exception:
                flange_pose = None
        try:
            can_fps = round(float(r.get_fps()), 1)
        except Exception:
            can_fps = 0.0
        max_vel = max(vels) if len(vels) == 6 else None
        now_m = time.monotonic()
        if max_vel is None:
            self._still_since = None
            moving = enabled > 0 and st.motion_status != 0
        elif max_vel >= .03:
            self._still_since = None
            moving = enabled > 0
        else:
            if self._still_since is None:
                self._still_since = now_m
            settled = (now_m - self._still_since) >= .45
            moving = enabled > 0 and st.motion_status != 0 and not settled
        return dict(q=q, width=width, enabled=enabled, fault=fault, recoverable=recoverable,
                    moving=moving, max_vel=max_vel, fw=self.firmware, fw_info=self.fw_info,
                    flange_pose=flange_pose, drivers=driver_rows, can_fps=can_fps)

    def ensure_enabled(self, timeout=1.2):
        deadline = time.monotonic() + timeout
        while True:
            data = self.read()
            if data['enabled'] == 6 or (data['fault'] and not data.get('recoverable')):
                return data
            self.robot.enable()
            if time.monotonic() >= deadline:
                return self.read()
            time.sleep(.08)

    def soft_release(self, target_deg, duration=1.5):
        """Fade MIT holding stiffness smoothly to zero with gentle damping so all joints settle silently."""
        if not hasattr(self.robot, 'move_mit'):
            return
        try:
            d = self.read()
        except Exception:
            return
        if d['enabled'] != 6 or (d['fault'] and not d.get('recoverable')):
            return
        p_hold = [math.radians(a) for a in target_deg]
        kp_start = (10.0, 35.0, 30.0, 35.0, 6.0, 6.0)
        kd_soft = (0.6, 1.5, 1.2, 0.9, 0.3, 0.3)
        t0 = time.monotonic()
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= duration:
                break
            alpha = max(0.0, 1.0 - elapsed / duration)
            kp_scale = alpha * alpha
            kd_scale = 1.0 if elapsed < duration - .25 else max(.15, (duration - elapsed) / .25)
            for j in range(1, 7):
                self.robot.move_mit(
                    joint_index=j,
                    p_des=p_hold[j - 1],
                    v_des=0.0,
                    kp=kp_start[j - 1] * kp_scale,
                    kd=kd_soft[j - 1] * kd_scale,
                    t_ff=0.0,
                )
            time.sleep(.02)

    def disable_all(self, timeout=.8, soft_target=None):
        if soft_target is not None:
            try:
                self.soft_release(soft_target)
            except Exception:
                pass
        deadline = time.monotonic() + timeout
        try:
            self.tool.disable_gripper()
        except Exception:
            pass
        while True:
            self.robot.disable()
            try:
                data = self.read()
                if data['enabled'] == 0:
                    return data
            except Exception:
                return None
            if time.monotonic() >= deadline:
                return data
            time.sleep(.08)


def in_range(q):
    return all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS))


class Controller:
    def __init__(self):
        self.hw = None
        self.model = 'piper_x'
        self.reset_sim()

    def _profile(self):
        return ARM_PROFILES.get(self.model, ARM_PROFILES['piper_x'])

    def reset_sim(self, keep_q=None, keep_width=None):
        prof = self._profile()
        dof = prof['dof']
        if (isinstance(keep_q, (list, tuple)) and len(keep_q) >= dof
                and all(type(v) in (int, float) and math.isfinite(v) for v in keep_q[:dof])):
            dq = [round(float(v), 3) for v in keep_q[:dof]]
        else:
            dq = list(prof['default_q'])
        if type(keep_width) in (int, float) and math.isfinite(keep_width):
            dw = round(max(0.0, min(100.0, float(keep_width))), 1)
        else:
            dw = 48
        self.data = dict(q=dq, width=dw, fault='', recoverable=False, moving=False, max_vel=0.0,
                         enabled=dof, fw='', fw_info={}, flange_pose=None, drivers=[], can_fps=0.0)
        self.unlocked, self.stopped = True, False
        self.homed, self.homing, self.disconnecting = True, False, False
        self.next_move = 0
        self.timeout_fault = ''
        self.notice = ''
        self.notice_id = 0
        self.last_seen = time.monotonic()
        self.rev = getattr(self, 'rev', 0) + 1
        self.pending = None

    def lock(self):
        self.unlocked = False
        self.homing = False
        self.disconnecting = False
        self.pending = None
        self.rev += 1

    def _finish_disconnect(self, disable=False, soft_target=None):
        last_q = self.data.get('q')
        last_width = self.data.get('width')
        if self.hw:
            if disable:
                try:
                    final_data = self.hw.disable_all(soft_target=soft_target)
                    if isinstance(final_data, dict):
                        if final_data.get('q'):
                            last_q = final_data['q']
                        if final_data.get('width') is not None:
                            last_width = final_data['width']
                except Exception:
                    pass
                if not last_q and soft_target is not None:
                    last_q = list(soft_target)
                if last_width is None and soft_target is not None:
                    last_width = 0.0
            self.hw.close()
            self.hw = None
        self.reset_sim(keep_q=last_q, keep_width=last_width)

    def _send_plan_step(self, plan):
        _, target, speed = plan['waypoints'][plan['step']]
        now = time.monotonic()
        if self.hw:
            self.hw.robot.set_speed_percent(speed)
            self.hw.robot.move_j([math.radians(a) for a in target])
            widths = plan.get('widths')
            if widths and widths[plan['step']] is not None and self.data.get('width') is not None:
                w = max(0.0, min(100.0, float(widths[plan['step']])))
                self.hw.tool.move_gripper_m(value=w / 1000.0, force=.5)
        plan['phase'] = 'move'
        plan['started'] = now
        plan['sim_ts'] = now
        plan['deadline'] = now + (6.0 if plan['mode'] == 'jog' else 25.0)

    def _start_sequence(self, title, steps, cur_q, loops=1):
        # steps: list of (label, q_deg, width_or_None, speed[, dwell_s])
        start_z = fk_min_z(cur_q)
        floor_z = min(start_z - 15.0, 20.0)
        seq = [
            (item[0], item[1], item[2], item[3], float(item[4]) if len(item) > 4 else 0.0)
            for item in steps
        ]
        first_q = seq[0][1]
        if _seg_min_z(cur_q, first_q)[0] < floor_z:
            lift_q = [cur_q[0], 50.0, -60.0, -10.0, 0.0, 0.0]
            seq.insert(0, ('抬臂起势', lift_q, None, min(15, seq[0][3]), 0.0))
        prev = list(cur_q)
        for _, target, _, _, _ in seq:
            mz, _ = _seg_min_z(prev, target)
            require(mz >= floor_z, '动作序列中存在过低或可能刮擦桌面的路径，已拦截。请调高姿态高度后重试。')
            prev = target
        loops_total = max(1, min(10, int(loops)))
        if loops_total > 1 and len(seq) > 1:
            mz_loop, _ = _seg_min_z(seq[-1][1], seq[0][1])
            require(mz_loop >= floor_z, '循环回跳路径过低，可能刮擦桌面，已拦截。')
        now = time.monotonic()
        plan = dict(
            mode='seq',
            title=title,
            waypoints=[(lbl, list(q), int(spd)) for lbl, q, _, spd, _ in seq],
            widths=[w for _, _, w, _, _ in seq],
            dwells=[max(0.0, min(10.0, dw)) for _, _, _, _, dw in seq],
            loop_idx=0,
            loops_total=loops_total,
            step=0,
            phase='move',
            dwell_until=0.0,
            started=now,
            sim_ts=now,
            deadline=now + 25.0,
            grip_deadline=now,
            grip_zero=False,
        )
        self.pending = plan
        self._send_plan_step(plan)

    def _stage_text(self):
        if not self.pending:
            return ''
        if self.pending['mode'] == 'jog':
            return ''
        if self.pending['mode'] == 'move':
            return f"J{self.pending['joint'] + 1} → {self.pending['target']:.1f}°"
        if self.pending['mode'] in ('sim_move', 'cart_move'):
            return self.pending.get('label', '移动中')
        if self.pending['mode'] == 'grip_move':
            return f"夹爪 → {self.pending['target_width']:.0f} mm"
        if self.pending['phase'] == 'grip':
            return '先闭合夹爪'
        idx = self.pending['step']
        total = len(self.pending['waypoints'])
        label = self.pending['waypoints'][idx][0]
        loops_total = self.pending.get('loops_total', 1)
        loop_txt = f" (第{self.pending.get('loop_idx', 0) + 1}/{loops_total}轮)" if loops_total > 1 else ''
        dwell_txt = ''
        if self.pending['phase'] == 'dwell':
            dwells = self.pending.get('dwells') or []
            dw = dwells[idx] if idx < len(dwells) else 0.0
            dwell_txt = f' · 停顿 {dw:.1f}s'
        return f'{idx + 1}/{total} {label}{loop_txt}{dwell_txt}'

    def preview_cartesian(self, body):
        """Read-only IK and tabletop-clearance preview for Cartesian control & vision targeting."""
        prof = self._profile()
        if prof['dof'] != 6:
            return {'ok': False, 'error': '当前型号非 6 轴 PiPER X，暂不支持末端笛卡尔逆解。'}
        raw_q = body.get('q')
        if (isinstance(raw_q, list) and len(raw_q) >= 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in raw_q[:6])):
            cur_q = [float(v) for v in raw_q[:6]]
        elif self.data.get('q') and len(self.data['q']) >= 6:
            cur_q = [float(v) for v in self.data['q'][:6]]
        else:
            return {'ok': False, 'error': '尚未读取到有效的机械臂关节角度。'}
        ref = str(body.get('ref') or 'tcp')
        if ref not in ('tcp', 'flange'):
            return {'ok': False, 'error': '参考坐标系无效。'}
        target = body.get('target')
        delta = body.get('delta')
        if target is not None:
            if not (isinstance(target, list) and len(target) == 6
                    and all(type(v) in (int, float) and math.isfinite(v) for v in target)):
                return {'ok': False, 'error': '目标位姿需为 6 个有效数值 [X,Y,Z,Rx,Ry,Rz]。'}
        elif delta is not None:
            if not (isinstance(delta, list) and len(delta) == 6
                    and all(type(v) in (int, float) and math.isfinite(v) for v in delta)):
                return {'ok': False, 'error': '位姿增量需为 6 个有效数值。'}
        else:
            return {'ok': False, 'error': '未提供目标位姿或增量。'}
        max_jump = body.get('max_jump_deg', 65.0)
        if not (type(max_jump) in (int, float) and math.isfinite(max_jump) and 5.0 <= max_jump <= 180.0):
            max_jump = 65.0
        ik = solve_pose_ik(cur_q, target_pose=target, delta=delta, ref=ref,
                           limits=prof['limits'], max_jump_deg=float(max_jump))
        if not ik['ok']:
            return {
                'ok': False,
                'q': ik.get('q'),
                'pose': ik.get('pose'),
                'ref': ref,
                'max_jump_deg': ik.get('max_jump_deg'),
                'pos_err_mm': ik.get('pos_err_mm'),
                'rot_err_deg': ik.get('rot_err_deg'),
                'error': ik.get('error') or '逆解失败。',
            }
        min_z_mm, _ = _seg_min_z(cur_q, ik['q'])
        floor_z = min(fk_min_z(cur_q) - 15.0, 20.0)
        safe = min_z_mm >= floor_z
        return {
            'ok': safe,
            'q': ik['q'],
            'pose': ik['pose'],
            'ref': ref,
            'min_z_mm': round(min_z_mm, 1),
            'max_jump_deg': ik['max_jump_deg'],
            'pos_err_mm': ik['pos_err_mm'],
            'rot_err_deg': ik['rot_err_deg'],
            'error': '' if safe else f'预测路径最低离地 {min_z_mm:.0f} mm，存在刮擦桌面风险。',
        }

    def _start_go_zero(self, mode):
        self.data = self.hw.ensure_enabled()
        require(self.data['enabled'] == 6 and (not self.data['fault'] or self.data.get('recoverable')),
                '尚未确认全部使能，请查看反馈后再重试。')
        raw_wps, min_z = plan_safe_home(self.data['q'])
        start_z = fk_min_z(self.data['q'])
        require(min_z >= min(start_z - 15.0, 15.0),
                '当前姿态过低且自动回零路径存在刮擦桌面风险，已拦截自动复位；请先手动抬高机械臂后再试。')
        waypoints = [(label, wp, HOME_SPEED) for label, wp in raw_wps]
        if mode == 'disconnect':
            # If already at HOME_POSE, skip redundant zero move and go straight to slow wrist soft-landing.
            if len(waypoints) == 1 and max(abs(a) for a in self.data['q']) < 1.0:
                waypoints = []
            waypoints.append(('腕部软着陆停放', PARK_POSE.copy(), PARK_SPEED))
        now = time.monotonic()
        width = self.data['width']
        plan = dict(mode=mode, waypoints=waypoints, step=0,
                    phase='move', started=now, deadline=now + 25.0,
                    grip_deadline=now + 1.5, grip_zero=width is not None)
        self.unlocked = False
        self.homing = (mode == 'home')
        self.disconnecting = (mode == 'disconnect')
        self.pending = plan
        self.next_move = now + .8
        if width is not None and width > 2.0:
            # Close gripper FIRST before any arm link moves, preventing tabletop snagging.
            self.hw.tool.move_gripper_m(value=0.0, force=.5)
            plan['phase'] = 'grip'
            plan['deadline'] = now + 25.0
        else:
            if width is not None:
                self.hw.tool.move_gripper_m(value=0.0, force=.5)
            self._send_plan_step(plan)

    def refresh(self):
        if self.hw:
            try:
                self.data = self.hw.read()
            except Exception as exc:
                self.lock()
                self.data = dict(q=None, width=None, fault=str(exc), recoverable=False, moving=True,
                                 max_vel=None, enabled=None, fw=self.hw.firmware)
            d = self.data
            if self.unlocked and (d['fault'] or d['enabled'] != 6 or time.monotonic() - self.last_seen > 2):
                self.lock()
            if self.pending:
                plan = self.pending
                hard_fault = bool(d['fault']) and not (plan['mode'] in ('home', 'disconnect') and d.get('recoverable'))
                if d['q'] is None or hard_fault or d['enabled'] != 6:
                    self.lock()
                elif plan['phase'] == 'grip':
                    now = time.monotonic()
                    if d['width'] is None or d['width'] <= 2.0 or now >= plan['grip_deadline']:
                        self._send_plan_step(plan)
                elif plan['phase'] == 'dwell':
                    now = time.monotonic()
                    if now >= plan.get('dwell_until', 0.0):
                        is_final_step = (plan['step'] == len(plan['waypoints']) - 1)
                        loops_total = plan.get('loops_total', 1)
                        if not is_final_step:
                            plan['step'] += 1
                            self._send_plan_step(plan)
                        elif plan.get('loop_idx', 0) + 1 < loops_total:
                            plan['loop_idx'] = plan.get('loop_idx', 0) + 1
                            plan['step'] = 0
                            self._send_plan_step(plan)
                        else:
                            title = plan.get('title', '')
                            self.pending = None
                            self.notice = f'{title} 已完成'
                            self.notice_id += 1
                            self.rev += 1
                elif plan['mode'] == 'grip_move':
                    now = time.monotonic()
                    tw = plan['target_width']
                    cw = d['width']
                    if cw is None:
                        self.pending = None
                        self.rev += 1
                    else:
                        if abs(cw - tw) <= 1.8:
                            self.pending = None
                            self.rev += 1
                        else:
                            last_w = plan.get('last_w')
                            if last_w is None or abs(cw - last_w) > 0.3:
                                plan['last_w'] = cw
                                plan['still_since'] = now
                            elif now >= plan['started'] + 0.35 and now - plan['still_since'] >= 0.35:
                                self.pending = None
                                self.rev += 1
                            elif now > plan['deadline']:
                                self.pending = None
                                self.notice = '夹爪已停稳（可能受阻或已达物理限位）'
                                self.notice_id += 1
                                self.rev += 1
                else:
                    _, target, _ = plan['waypoints'][plan['step']]
                    is_final = (plan['step'] == len(plan['waypoints']) - 1)
                    now = time.monotonic()
                    if plan['mode'] in ('jog', 'move', 'cart_move'):
                        err_all = max(abs(a - b) for a, b in zip(d['q'], target))
                        if plan['mode'] == 'cart_move':
                            err_j = err_all
                            arrived = (not d['moving']) and err_all < 1.0
                        else:
                            j_idx = plan['joint']
                            err_j = abs(d['q'][j_idx] - target[j_idx])
                            arrived = (not d['moving']) and err_j < .55 and err_all < 1.2
                        if not arrived:
                            vel = d.get('max_vel')
                            still = (not d['moving']) or (vel is not None and vel < .03)
                            if still and now >= plan['started'] + .5:
                                if plan['still_since'] is None:
                                    plan['still_since'] = now
                                elif now - plan['still_since'] >= .4:
                                    arrived = True
                                    if err_j >= .8:
                                        lbl = plan.get('label', '目标位姿') if plan['mode'] == 'cart_move' else f'J{plan["joint"] + 1}'
                                        self.notice = f'{lbl} 已停稳（目标未完全到达，可能触及机械臂内部限位）'
                                        self.notice_id += 1
                            else:
                                plan['still_since'] = None
                    elif not is_final:
                        tol = 2.4 if plan['mode'] == 'seq' else 2.0
                        arrived = max(abs(a - b) for a, b in zip(d['q'], target)) < tol
                    else:
                        tol = 1.5 if plan['mode'] == 'seq' else .6
                        joints_ok = (not d['moving']) and max(abs(a - b) for a, b in zip(d['q'], target)) < tol
                        grip_ok = (not plan['grip_zero'] or d['width'] is None or d['width'] <= 2.0
                                   or now >= plan['started'] + 2.5)
                        arrived = joints_ok and grip_ok
                    if arrived:
                        if plan['mode'] == 'seq':
                            dwells = plan.get('dwells') or []
                            dw = dwells[plan['step']] if plan['step'] < len(dwells) else 0.0
                            if dw > 0.0:
                                plan['phase'] = 'dwell'
                                plan['dwell_until'] = now + dw
                                self.rev += 1
                                arrived = False
                            elif not is_final:
                                plan['step'] += 1
                                self._send_plan_step(plan)
                            elif plan.get('loop_idx', 0) + 1 < plan.get('loops_total', 1):
                                plan['loop_idx'] = plan.get('loop_idx', 0) + 1
                                plan['step'] = 0
                                self._send_plan_step(plan)
                            else:
                                title = plan.get('title', '')
                                self.pending = None
                                self.notice = f'{title} 已完成'
                                self.notice_id += 1
                                self.rev += 1
                        elif not is_final:
                            plan['step'] += 1
                            self._send_plan_step(plan)
                        else:
                            mode = plan['mode']
                            self.pending = None
                            if mode == 'home':
                                self.homing = False
                                self.homed = True
                                self.unlocked = True
                                self.rev += 1
                            elif mode == 'disconnect':
                                self._finish_disconnect(disable=True, soft_target=PARK_POSE)
                    elif now > plan['deadline']:
                        self.lock()
                        self.timeout_fault = '未确认到位，已锁定。请核对机械臂状态后点击「全部归零」或重新连接。'
            if self.hw and self.timeout_fault:
                d['fault'] = self.timeout_fault
                d['recoverable'] = True
        elif self.pending and self.pending['mode'] in ('seq', 'sim_move'):
            plan = self.pending
            now = time.monotonic()
            if plan['phase'] == 'dwell':
                if now >= plan.get('dwell_until', 0.0):
                    if plan['step'] < len(plan['waypoints']) - 1:
                        plan['step'] += 1
                        plan['phase'] = 'move'
                        plan['sim_ts'] = now
                    elif plan.get('loop_idx', 0) + 1 < plan.get('loops_total', 1):
                        plan['loop_idx'] = plan.get('loop_idx', 0) + 1
                        plan['step'] = 0
                        plan['phase'] = 'move'
                        plan['sim_ts'] = now
                    else:
                        title = plan.get('title', '动作序列')
                        self.pending = None
                        self.notice = f'{title} 已完成'
                        self.notice_id += 1
                        self.rev += 1
            else:
                dt = min(.25, max(.01, now - plan.get('sim_ts', now)))
                plan['sim_ts'] = now
                _, target, speed = plan['waypoints'][plan['step']]
                step_lim = max(22.0, speed * 3.8) * dt
                cur_q = self.data['q']
                nxt_q = [t if abs(t - a) <= step_lim else a + math.copysign(step_lim, t - a)
                         for a, t in zip(cur_q, target)]
                self.data['q'] = nxt_q
                widths = plan.get('widths')
                if widths and widths[plan['step']] is not None:
                    tw = float(widths[plan['step']])
                    cw = float(self.data['width'])
                    w_step = 55.0 * dt
                    self.data['width'] = tw if abs(tw - cw) <= w_step else cw + math.copysign(w_step, tw - cw)
                if max(abs(a - b) for a, b in zip(nxt_q, target)) < .25:
                    self.data['q'] = list(target)
                    if widths and widths[plan['step']] is not None:
                        self.data['width'] = float(widths[plan['step']])
                    if plan['mode'] == 'seq':
                        dwells = plan.get('dwells') or []
                        dw = dwells[plan['step']] if plan['step'] < len(dwells) else 0.0
                        if dw > 0.0:
                            plan['phase'] = 'dwell'
                            plan['dwell_until'] = now + dw
                            self.rev += 1
                        elif plan['step'] < len(plan['waypoints']) - 1:
                            plan['step'] += 1
                            plan['sim_ts'] = now
                        elif plan.get('loop_idx', 0) + 1 < plan.get('loops_total', 1):
                            plan['loop_idx'] = plan.get('loop_idx', 0) + 1
                            plan['step'] = 0
                            plan['sim_ts'] = now
                        else:
                            title = plan.get('title', '动作序列')
                            self.pending = None
                            self.notice = f'{title} 已完成'
                            self.notice_id += 1
                            self.rev += 1
                    else:
                        self.pending = None
                        self.rev += 1
        self.last_seen = time.monotonic()
        playing = bool(self.pending and self.pending['mode'] == 'seq')
        prof = self._profile()
        q_cur = self.data.get('q')
        flange = self.data.get('flange_pose')
        tcp_pose = None
        min_z = None
        if q_cur and len(q_cur) >= 6 and prof['dof'] == 6:
            try:
                min_z = round(fk_min_z(q_cur[:6]), 1)
                if flange is None:
                    flange = fk_pose_mm_deg(q_cur[:6])
                tcp_pose = fk_tcp_pose_mm_deg(q_cur[:6])
            except Exception:
                pass
        driver_warnings = []
        for row in self.data.get('drivers') or []:
            j = row.get('joint')
            mt = row.get('motor_temp')
            dt_c = row.get('driver_temp')
            volt = row.get('voltage')
            cur = row.get('current')
            if mt is not None and mt >= 60.0:
                driver_warnings.append(f'J{j} 电机温度偏高 ({mt:.0f}℃)')
            if dt_c is not None and dt_c >= 65.0:
                driver_warnings.append(f'J{j} 驱动温度偏高 ({dt_c:.0f}℃)')
            if volt is not None and volt < 21.5:
                driver_warnings.append(f'J{j} 供电电压偏低 ({volt:.1f}V)')
            if cur is not None and abs(cur) >= 3.5:
                driver_warnings.append(f'J{j} 电流偏大 ({cur:.2f}A)')
        return dict(**self.data, real=bool(self.hw), unlocked=self.unlocked, stopped=self.stopped,
                    homed=self.homed, homing=self.homing, disconnecting=self.disconnecting,
                    playing=playing, stage=self._stage_text(), notice=self.notice,
                    notice_id=self.notice_id, rev=self.rev, limits=prof['limits'],
                    model=prof['id'], model_name=prof['name'], dof=prof['dof'],
                    joint_names=prof['names'], min_z_mm=min_z, flange_pose_eff=flange,
                    tcp_pose_eff=tcp_pose, driver_warnings=driver_warnings,
                    demos=DEMO_CATALOG, waiting=bool(self.pending))

    def command(self, action, body):
        if action == 'stop':
            self.stopped = True
            self.lock()
            if self.hw:
                self.hw.robot.electronic_emergency_stop()
            return
        if action == 'lock':
            self.lock()
            return
        if action == 'cancel':
            if self.pending and self.pending['mode'] == 'seq':
                self.pending = None
                if self.hw and self.data.get('q') is not None:
                    self.hw.robot.set_speed_percent(5)
                    self.hw.robot.move_j([math.radians(a) for a in self.data['q']])
                    self.next_move = time.monotonic() + .4
                self.rev += 1
            return
        require(body.get('rev') == self.rev, '设备状态已改变，请刷新后重试。')
        if action == 'set_model':
            require(not self.hw, '真机连接期间不可切换机械臂型号，请先断开连接。')
            m = body.get('model')
            require(m in ARM_PROFILES, '未知机械臂型号。')
            self.model = m
            self.reset_sim()
            return
        if action == 'connect':
            require(not self.hw and body.get('confirm') is True, '请先确认连接条件。')
            req_model = body.get('model') or self.model
            if req_model in ARM_PROFILES:
                self.model = req_model
            hw = Hardware()
            try:
                data = hw.connect(model_id=self.model)
            except Exception:
                hw.close()
                raise
            self.hw, self.data, self.stopped = hw, data, False
            self.homed, self.homing, self.disconnecting = False, False, False
            self.timeout_fault = ''
            self.lock()
            self.next_move = 0
            return
        if action == 'disconnect':
            require(self.hw and body.get('confirm') is True, '请确认断开设备。')
            if body.get('reset', True) is False:
                self.lock()
                self._finish_disconnect(disable=False)
                return
            require(not self.stopped, '机械臂已停止，无法自动回零复位；请核对现场后选择「直接断开」。')
            state = self.refresh()
            require(not state['fault'] or state.get('recoverable'),
                    state['fault'] + ' 如需断开请选择「直接断开」。')
            require(not state['moving'] and not self.pending, '请等待当前运动结束，或选择「直接断开」。')
            q_now = state['q']
            already_parked = (
                q_now is not None
                and (state['width'] is None or state['width'] <= 2.0)
                and (
                    (state['enabled'] == 0 and abs(q_now[0]) < 10 and q_now[1] < 5
                     and q_now[2] > -5 and q_now[3] >= 28)
                    or max(abs(a - b) for a, b in zip(q_now, PARK_POSE)) < 2.0
                )
            )
            if already_parked:
                self.lock()
                self._finish_disconnect(disable=state['enabled'] != 0,
                                        soft_target=q_now if state['enabled'] == 6 else None)
                return
            self.timeout_fault = ''
            self._start_go_zero('disconnect')
            self.rev += 1
            return
        if action == 'reset':
            require(not self.hw, '只可复位模拟器。')
            self.reset_sim()
            return
        require(not self.stopped, '已停止。请先检查设备。')
        state = self.refresh()
        if action == 'home':
            require(not state['fault'] or state.get('recoverable'), state['fault'])
        else:
            require(not state['fault'], state['fault'])
        require(not state['moving'] and not self.pending and time.monotonic() >= self.next_move,
                '请等待运动结束后再操作。')
        if action == 'home':
            require(body.get('confirm') is True, '请先确认安全条件再执行归零。')
            self.timeout_fault = ''
            if self.hw:
                self._start_go_zero('home')
            else:
                self.data['q'] = HOME_POSE.copy()
                self.data['width'] = 0.0
                self.homed, self.homing, self.unlocked = True, False, True
        elif action == 'enable':
            require(body.get('confirm') is True and not self.unlocked, '请先确认安全条件。')
            require(self.homed, '请先执行全部归零，再解锁后续操作。')
            if self.hw:
                self.data = self.hw.ensure_enabled()
                require(self.data['enabled'] == 6 and not self.data['fault'] and not self.data['moving'],
                        '尚未确认全部使能，请查看反馈后再确认解锁。')
            self.unlocked = True
        elif action == 'disable':
            require(self.hw and body.get('confirm') is True, '请先托稳机械臂并确认。')
            self.homed = False
            self.lock()
            self.hw.robot.disable()
        else:
            require(self.homed, '请先执行全部归零，再进行点动操作。')
            require(self.unlocked and state['enabled'] == self._profile()['dof'], '请先使能并解锁。')
            if action == 'demo':
                if self.hw:
                    require(body.get('confirm') is True, '真机演示前请先确认安全条件。')
                name = body.get('name')
                speed = body.get('speed', 15)
                require(type(speed) in (int, float) and 5 <= speed <= 25, '演示速度需在 5% 至 25% 之间。')
                title, steps = build_demo(name, speed)
                require(steps is not None, '未知演示剧本。')
                self._start_sequence(title, steps, state['q'])
                self.rev += 1
                return
            if action == 'move_joint':
                prof = self._profile()
                dof = prof['dof']
                i = body.get('joint')
                target = body.get('target')
                speed = body.get('speed', 10)
                require(type(i) is int and 0 <= i < dof, '关节编号无效。')
                require(type(target) in (int, float) and math.isfinite(target), '目标角度无效。')
                require(type(speed) in (int, float) and 5 <= speed <= 20, '移动速度需在 5% 至 20% 之间。')
                lo, hi = prof['limits'][i]
                require(lo <= target <= hi, f'J{i + 1} 目标角度需在 {lo}° 至 {hi}° 范围内。')
                cur_q = list(state['q'])
                target_q = cur_q.copy()
                target_q[i] = float(target)
                travel = abs(target_q[i] - cur_q[i])
                if travel < 0.05:
                    self.rev += 1
                    return
                if dof == 6:
                    floor_z = min(fk_min_z(cur_q) - 15.0, 20.0)
                    require(_seg_min_z(cur_q, target_q)[0] >= floor_z,
                            '该目标角度路径过低，存在刮擦桌面风险，已拦截。')
                spd = int(speed)
                if self.hw:
                    self.hw.robot.set_speed_percent(spd)
                    self.hw.robot.move_j([math.radians(a) for a in target_q])
                    now = time.monotonic()
                    self.pending = dict(mode='move', waypoints=[('精准移动', target_q, spd)], step=0,
                                        joint=i, target=target_q[i], still_since=None,
                                        phase='move', started=now,
                                        deadline=now + min(22.0, max(6.0, travel / 2.5 + 4.0)),
                                        grip_deadline=now, grip_zero=False)
                else:
                    now = time.monotonic()
                    self.pending = dict(mode='sim_move', waypoints=[('模拟移动', target_q, spd)], step=0,
                                        label=f'J{i + 1} → {target_q[i]:.1f}°',
                                        phase='move', started=now, sim_ts=now,
                                        deadline=now + 10.0, grip_deadline=now, grip_zero=False)
                self.next_move = time.monotonic() + (.25 if self.hw else 0)
                self.rev += 1
                return
            if action == 'set_gripper':
                w = body.get('width')
                require(state['width'] is not None, '请检查夹爪反馈和宽度模式。')
                require(type(w) in (int, float) and math.isfinite(w), '夹爪目标宽度无效。')
                width = max(0.0, min(100.0, float(w)))
                if abs(width - state['width']) < 0.2:
                    self.rev += 1
                    return
                if self.hw:
                    self.hw.tool.move_gripper_m(value=width / 1000.0, force=.5)
                    now = time.monotonic()
                    self.pending = dict(mode='grip_move', waypoints=[], step=0,
                                        target_width=width, last_w=state['width'], still_since=now,
                                        phase='move', started=now, deadline=now + 4.0,
                                        grip_deadline=now, grip_zero=False)
                else:
                    self.data['width'] = round(width, 1)
                self.next_move = time.monotonic() + (.25 if self.hw else 0)
                self.rev += 1
                return
            if action == 'move_cartesian':
                prof = self._profile()
                require(prof['dof'] == 6, '当前型号非 6 轴 PiPER X，暂不支持末端笛卡尔控制。')
                ref = str(body.get('ref') or 'tcp')
                require(ref in ('tcp', 'flange'), '参考坐标系无效。')
                speed = body.get('speed', 10)
                require(type(speed) in (int, float) and 5 <= speed <= 20, '移动速度需在 5% 至 20% 之间。')
                target = body.get('target')
                delta = body.get('delta')
                if target is not None:
                    require(isinstance(target, list) and len(target) == 6
                            and all(type(v) in (int, float) and math.isfinite(v) for v in target),
                            '目标位姿无效。')
                elif delta is not None:
                    require(isinstance(delta, list) and len(delta) == 6
                            and all(type(v) in (int, float) and math.isfinite(v) for v in delta),
                            '位姿增量无效。')
                else:
                    raise Refused('未提供目标位姿或增量。')
                cur_q = list(state['q'])
                max_jump = body.get('max_jump_deg', 65.0)
                if not (type(max_jump) in (int, float) and math.isfinite(max_jump) and 5.0 <= max_jump <= 180.0):
                    max_jump = 65.0
                ik = solve_pose_ik(cur_q, target_pose=target, delta=delta, ref=ref,
                                   limits=prof['limits'], max_jump_deg=float(max_jump))
                require(ik['ok'], ik['error'])
                target_q = ik['q']
                jump = max(abs(a - b) for a, b in zip(target_q, cur_q))
                if jump < 0.05:
                    self.rev += 1
                    return
                floor_z = min(fk_min_z(cur_q) - 15.0, 20.0)
                require(_seg_min_z(cur_q, target_q)[0] >= floor_z,
                        '该末端目标路径过低，存在刮擦桌面风险，已拦截。')
                spd = int(speed)
                label = str(body.get('label') or '末端移动')[:20]
                if self.hw:
                    self.hw.robot.set_speed_percent(spd)
                    self.hw.robot.move_j([math.radians(a) for a in target_q])
                    now = time.monotonic()
                    self.pending = dict(mode='cart_move', waypoints=[(label, target_q, spd)], step=0,
                                        label=label, still_since=None,
                                        phase='move', started=now,
                                        deadline=now + min(22.0, max(6.0, jump / 2.5 + 4.0)),
                                        grip_deadline=now, grip_zero=False)
                else:
                    now = time.monotonic()
                    self.pending = dict(mode='sim_move', waypoints=[(label, target_q, spd)], step=0,
                                        label=label,
                                        phase='move', started=now, sim_ts=now,
                                        deadline=now + 10.0, grip_deadline=now, grip_zero=False)
                self.next_move = time.monotonic() + (.25 if self.hw else 0)
                self.rev += 1
                return
            if action == 'play':
                if self.hw:
                    require(body.get('confirm') is True, '真机播放书签序列前请先确认安全条件。')
                raw_steps = body.get('steps')
                speed = body.get('speed', 15)
                loops = body.get('loops', 1)
                require(isinstance(raw_steps, list) and 1 <= len(raw_steps) <= 30, '动作序列需包含 1 至 30 个姿态点。')
                require(type(speed) in (int, float) and 5 <= speed <= 25, '播放速度需在 5% 至 25% 之间。')
                require(type(loops) is int and 1 <= loops <= 10, '循环次数需在 1 至 10 次之间。')
                parsed = []
                for idx, item in enumerate(raw_steps):
                    require(isinstance(item, dict), '姿态格式无效。')
                    q_item = item.get('q')
                    require(isinstance(q_item, list) and len(q_item) == 6
                            and all(type(v) in (int, float) and math.isfinite(v) for v in q_item),
                            f'第 {idx + 1} 个姿态角度无效。')
                    w_item = item.get('width')
                    if w_item is not None:
                        require(type(w_item) in (int, float) and math.isfinite(w_item), '夹爪宽度无效。')
                        w_item = max(0.0, min(100.0, float(w_item)))
                    s_item = item.get('speed')
                    if s_item is not None:
                        require(type(s_item) in (int, float) and 5 <= s_item <= 25, f'第 {idx + 1} 步速度需在 5% 至 25% 之间。')
                        step_spd = int(s_item)
                    else:
                        step_spd = int(speed)
                    d_item = item.get('dwell', 0.0)
                    if d_item is None:
                        d_item = 0.0
                    require(type(d_item) in (int, float) and math.isfinite(d_item) and 0.0 <= d_item <= 10.0,
                            f'第 {idx + 1} 步停顿时间需在 0 至 10 秒之间。')
                    label = str(item.get('name') or f'姿态 {idx + 1}')[:20]
                    parsed.append((label, [float(v) for v in q_item], w_item, step_spd, float(d_item)))
                title = str(body.get('title') or (parsed[0][0] if len(parsed) == 1 else '姿态书签序列'))[:24]
                self._start_sequence(title, parsed, state['q'], loops=loops)
                self.rev += 1
                return
            delta = body.get('delta')
            require(type(delta) in (int, float), '步长无效。')
            if action == 'jog':
                i = body.get('joint')
                require(type(i) is int and 0 <= i < 6 and abs(delta) in (.5, 1, 2), '关节或步长无效。')
                q = state['q'].copy()
                q[i] += delta
                require(all(math.isfinite(a) for a in q), '目标角度无效。')
                if self.hw:
                    self.hw.robot.set_speed_percent(5)
                    self.hw.robot.move_j([math.radians(a) for a in q])
                    now = time.monotonic()
                    self.pending = dict(mode='jog', waypoints=[('点动', q, 5)], step=0,
                                        joint=i, still_since=None,
                                        phase='move', started=now, deadline=now + 6.0,
                                        grip_deadline=now, grip_zero=False)
                else:
                    self.data['q'] = q
            elif action == 'grip':
                require(state['width'] is not None and abs(delta) == 5, '请检查夹爪反馈和宽度模式。')
                width = min(100, max(0, state['width'] + delta))
                require(width != state['width'], '夹爪已到限位。')
                if self.hw:
                    self.hw.tool.move_gripper_m(value=width / 1000, force=.5)
                else:
                    self.data['width'] = width
            else:
                raise Refused('未知操作。')
            self.next_move = time.monotonic() + (.25 if self.hw else 0)
        self.rev += 1
