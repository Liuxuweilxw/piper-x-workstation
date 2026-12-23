"""AgileX PiPER X CAN hardware adapter and USB-to-CAN discovery."""
from __future__ import annotations

import math
import sys
import time
from typing import Any, Sequence

from core.config import ARM_PROFILES
from core.errors import Refused, require
from core.logging_setup import get_logger

logger = get_logger('hardware.arm')


def fresh(frame: Any) -> bool:
    """Return True if a CAN feedback frame arrived within the fresh window."""
    return frame is not None and -0.03 <= time.time() - frame.timestamp <= 0.35


def healthy(foc: Any, extra: Sequence[str]) -> bool:
    """Check FOC driver status flags for faults, over-temp, over-current, or low voltage."""
    return not any(
        getattr(foc, k)
        for k in [
            'voltage_too_low',
            'motor_overheating',
            'driver_overcurrent',
            'driver_overheating',
            'driver_error_status',
            *extra,
        ]
    )


def detect_arm_hardware(connected_hw: Hardware | None = None, current_model: str = 'piper_x') -> dict[str, Any]:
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
    devs: list[Any] = []
    err = ''
    if sys.platform == 'win32':
        try:
            import can

            devs = list(can.detect_available_configs('agx_cando') or [])
        except Exception as exc:
            err = str(exc)
            logger.debug('CAN hardware probe failed: %s', exc)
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
            if devs
            else '未检测到原装 USB 转 CAN 模块，当前处于模拟模式。'
        ),
    }


class Hardware:
    """Thin pyAgxArm CAN driver adapter enforcing fresh telemetry and safe shutdown."""

    def __init__(self) -> None:
        self.robot: Any = None
        self.tool: Any = None
        self.firmware: str = ''
        self.fw_info: dict[str, Any] = {}
        self.model_id: str = 'piper_x'
        self._still_since: float | None = None

    def _joint_pairs(self) -> list[Any]:
        return [getattr(self.robot._parser, 'joint_' + k, None) for k in ('12', '34', '56')]

    def _query_version(self) -> str:
        r = self.robot
        # pyAgxArm drops firmware segments while its first FPS sample is zero.
        deadline = time.monotonic() + 1.8
        while r.get_fps() <= 0 and time.monotonic() < deadline:
            require(not r.has_comm_error(), 'CAN 接收异常。请检查模块和驱动。')
            time.sleep(0.025)

        def diagnose(reason: str) -> None:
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
            # Always start from a clean firmware buffer to avoid partial-reply contamination.
            old = getattr(r._parser, 'firmware_info', None)
            if old is not None:
                old.msg.clear()
            if attempt:
                ctx = getattr(r, '_ctx', None)
                stamps = getattr(ctx, '_req_stamp', None)
                if isinstance(stamps, dict):
                    stamps.pop('firmware_info', None)
                time.sleep(0.017)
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
        raise Refused('未读到完整固件版本。')

    def connect(self, model_id: str = 'piper_x') -> dict[str, Any]:
        """Connect to the single attached AgileX USB-to-CAN adapter and verify telemetry."""
        require(sys.platform == 'win32', '真机需要在 Windows 10/11 x64 使用配套 USB 转 CAN 模块。')
        import can
        from pyAgxArm import (
            AgxArmFactory,
            ArmModel,
            PiperFW,
            create_agx_arm_config,
            resolve_firmware_profile,
        )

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

        def open_bus(profile: Any) -> None:
            cfg = create_agx_arm_config(
                robot=arm_model,
                firmeware_version=profile,
                interface='agx_cando',
                channel='0',
                bitrate=1000000,
            )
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
                time.sleep(0.05)

    def close(self) -> None:
        """Close the CAN connection and clear SDK handles."""
        if self.robot:
            self.robot.disconnect()
            self.robot = self.tool = None

    def _read_driver_rows(self, drivers: Sequence[Any]) -> tuple[list[dict[str, Any]], list[float]]:
        r = self.robot
        vels: list[float] = []
        driver_rows: list[dict[str, Any]] = []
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
                'voltage': round(float(volt_raw), 1)
                if isinstance(volt_raw, (int, float)) and math.isfinite(volt_raw)
                else None,
                'driver_temp': round(float(dtemp_raw), 1)
                if isinstance(dtemp_raw, (int, float)) and math.isfinite(dtemp_raw)
                else None,
                'motor_temp': round(float(mtemp_raw), 1)
                if isinstance(mtemp_raw, (int, float)) and math.isfinite(mtemp_raw)
                else None,
                'current': cur_val,
                'healthy': bool(healthy(foc, ['collision_status', 'stall_status'])),
            })
        return driver_rows, vels

    def read(self) -> dict[str, Any]:
        """Read and validate a complete fresh telemetry snapshot from the robot and gripper."""
        r = self.robot
        require(not r.has_comm_error(), 'CAN 通信异常，请检查连接。')
        angles, status = r.get_joint_angles(), r.get_arm_status()
        pairs = self._joint_pairs()
        drivers = [r.get_driver_states(i) for i in range(1, 7)]
        require(
            all(map(fresh, [angles, status, *pairs, *drivers])),
            f'关节反馈 {2 * sum(map(fresh, pairs))}/6 · 驱动反馈 {sum(map(fresh, drivers))}/6 · '
            f'状态帧{"正常" if fresh(status) else "缺失"}。反馈不完整，请检查 CAN 和电源。',
        )
        q = [math.degrees(a) for a in angles.msg]
        require(len(q) == 6 and all(math.isfinite(a) for a in q), '角度数据无效。')
        st = status.msg
        focs = [d.msg.foc_status for d in drivers]
        enabled = sum(bool(f.driver_enable_status) for f in focs)

        fault = ''
        recoverable = False
        if (
            st.arm_status == 4
            and not st.err_code
            and st.ctrl_mode in (0, 1)
            and st.teach_status == 0
            and all(healthy(f, ['collision_status', 'stall_status']) for f in focs)
        ):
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
        if (
            fresh(gr)
            and gr.msg.mode == 'width'
            and math.isfinite(gr.msg.value)
            and -0.02 <= gr.msg.value <= 0.12
            and healthy(gr.msg.foc_status, ['sensor_status'])
        ):
            width = gr.msg.value * 1000

        driver_rows, vels = self._read_driver_rows(drivers)
        flange_pose = None
        if hasattr(r, 'get_flange_pose'):
            try:
                fp = r.get_flange_pose()
                if fresh(fp) and fp.msg and len(fp.msg) == 6 and all(math.isfinite(v) for v in fp.msg):
                    flange_pose = [
                        round(fp.msg[0] * 1000.0, 1),
                        round(fp.msg[1] * 1000.0, 1),
                        round(fp.msg[2] * 1000.0, 1),
                        round(math.degrees(fp.msg[3]), 1),
                        round(math.degrees(fp.msg[4]), 1),
                        round(math.degrees(fp.msg[5]), 1),
                    ]
            except Exception as exc:
                logger.debug('get_flange_pose failed: %s', exc)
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
        elif max_vel >= 0.03:
            self._still_since = None
            moving = enabled > 0
        else:
            if self._still_since is None:
                self._still_since = now_m
            settled = (now_m - self._still_since) >= 0.45
            moving = enabled > 0 and st.motion_status != 0 and not settled

        return dict(
            q=q,
            width=width,
            enabled=enabled,
            fault=fault,
            recoverable=recoverable,
            moving=moving,
            max_vel=max_vel,
            fw=self.firmware,
            fw_info=self.fw_info,
            flange_pose=flange_pose,
            drivers=driver_rows,
            can_fps=can_fps,
        )

    def ensure_enabled(self, timeout: float = 1.2) -> dict[str, Any]:
        """Request motor enable until all 6 axes report enabled or timeout expires."""
        deadline = time.monotonic() + timeout
        while True:
            data = self.read()
            if data['enabled'] == 6 or (data['fault'] and not data.get('recoverable')):
                return data
            self.robot.enable()
            if time.monotonic() >= deadline:
                return self.read()
            time.sleep(0.08)

    def soft_release(self, target_deg: Sequence[float], duration: float = 1.5) -> None:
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
            kd_scale = 1.0 if elapsed < duration - 0.25 else max(0.15, (duration - elapsed) / 0.25)
            for j in range(1, 7):
                self.robot.move_mit(
                    joint_index=j,
                    p_des=p_hold[j - 1],
                    v_des=0.0,
                    kp=kp_start[j - 1] * kp_scale,
                    kd=kd_soft[j - 1] * kd_scale,
                    t_ff=0.0,
                )
            time.sleep(0.02)

    def disable_all(self, timeout: float = 0.8, soft_target: Sequence[float] | None = None) -> dict[str, Any] | None:
        """Optionally soft-release via MIT damping, then disable gripper and all arm axes."""
        if soft_target is not None:
            try:
                self.soft_release(soft_target)
            except Exception as exc:
                logger.debug('soft_release skipped: %s', exc)
        deadline = time.monotonic() + timeout
        try:
            self.tool.disable_gripper()
        except Exception as exc:
            logger.debug('disable_gripper failed: %s', exc)
        data = None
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
            time.sleep(0.08)


__all__ = ['Hardware', 'detect_arm_hardware', 'fresh', 'healthy']
