"""Explicit, bounded manual & sequence motion controller for PiPER X."""
from __future__ import annotations

import math
import time
from typing import Any, Callable, Sequence

from core.config import (
    ARM_PROFILES,
    CURRENT_HIGH_WARN_A,
    DRIVER_TEMP_WARN_C,
    HOME_POSE,
    HOME_SPEED,
    MOTOR_TEMP_WARN_C,
    PARK_POSE,
    PARK_SPEED,
    VOLTAGE_LOW_WARN_V,
)
from core.errors import Refused, require
from core.kinematics import fk_pose_mm_deg, fk_tcp_pose_mm_deg, solve_pose_ik
from core.logging_setup import get_logger
from core.safety import fk_min_z, plan_safe_home, segment_min_z
from hardware.arm_driver import Hardware
from services.demos import DEMO_CATALOG, build_demo

logger = get_logger('services.controller')


class Controller:
    """Safety-interlocked state machine managing simulated and real PiPER X motion."""

    def __init__(self) -> None:
        self.hw: Hardware | None = None
        self.model: str = 'piper_x'
        self.data: dict[str, Any] = {}
        self.unlocked: bool = True
        self.stopped: bool = False
        self.homed: bool = True
        self.homing: bool = False
        self.disconnecting: bool = False
        self.next_move: float = 0.0
        self.timeout_fault: str = ''
        self.notice: str = ''
        self.notice_id: int = 0
        self.last_seen: float = 0.0
        self.rev: int = 0
        self.pending: dict[str, Any] | None = None
        self.reset_sim()

    def _profile(self) -> dict[str, Any]:
        return ARM_PROFILES.get(self.model, ARM_PROFILES['piper_x'])

    def reset_sim(
        self,
        keep_q: Sequence[float] | None = None,
        keep_width: float | None = None,
    ) -> None:
        """Reset controller to simulation mode, optionally preserving the last real pose."""
        prof = self._profile()
        dof = prof['dof']
        if (
            isinstance(keep_q, (list, tuple))
            and len(keep_q) >= dof
            and all(type(v) in (int, float) and math.isfinite(v) for v in keep_q[:dof])
        ):
            dq = [round(float(v), 3) for v in keep_q[:dof]]
        else:
            dq = list(prof['default_q'])
        if type(keep_width) in (int, float) and math.isfinite(keep_width):
            dw: float | int = round(max(0.0, min(100.0, float(keep_width))), 1)
        else:
            dw = 48
        self.data = dict(
            q=dq,
            width=dw,
            fault='',
            recoverable=False,
            moving=False,
            max_vel=0.0,
            enabled=dof,
            fw='',
            fw_info={},
            flange_pose=None,
            drivers=[],
            can_fps=0.0,
        )
        self.unlocked, self.stopped = True, False
        self.homed, self.homing, self.disconnecting = True, False, False
        self.next_move = 0.0
        self.timeout_fault = ''
        self.notice = ''
        self.notice_id = 0
        self.last_seen = time.monotonic()
        self.rev += 1
        self.pending = None

    def lock(self) -> None:
        """Immediately lock motion commands and clear any pending plan."""
        self.unlocked = False
        self.homing = False
        self.disconnecting = False
        self.pending = None
        self.rev += 1

    def _finish_disconnect(self, disable: bool = False, soft_target: Sequence[float] | None = None) -> None:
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
                except Exception as exc:
                    logger.warning('disable_all during disconnect failed: %s', exc)
                if not last_q and soft_target is not None:
                    last_q = list(soft_target)
                if last_width is None and soft_target is not None:
                    last_width = 0.0
            self.hw.close()
            self.hw = None
        self.reset_sim(keep_q=last_q, keep_width=last_width)

    def _send_plan_step(self, plan: dict[str, Any]) -> None:
        _, target, speed = plan['waypoints'][plan['step']]
        now = time.monotonic()
        if self.hw:
            self.hw.robot.set_speed_percent(speed)
            self.hw.robot.move_j([math.radians(a) for a in target])
            widths = plan.get('widths')
            if widths and widths[plan['step']] is not None and self.data.get('width') is not None:
                w = max(0.0, min(100.0, float(widths[plan['step']])))
                self.hw.tool.move_gripper_m(value=w / 1000.0, force=0.5)
        plan['phase'] = 'move'
        plan['started'] = now
        plan['sim_ts'] = now
        plan['deadline'] = now + (6.0 if plan['mode'] == 'jog' else 25.0)

    def _start_sequence(self, title: str, steps: Sequence[tuple[Any, ...]], cur_q: Sequence[float], loops: int = 1) -> None:
        start_z = fk_min_z(cur_q)
        floor_z = min(start_z - 15.0, 20.0)
        seq = [
            (item[0], item[1], item[2], item[3], float(item[4]) if len(item) > 4 else 0.0)
            for item in steps
        ]
        first_q = seq[0][1]
        if segment_min_z(cur_q, first_q)[0] < floor_z:
            lift_q = [cur_q[0], 50.0, -60.0, -10.0, 0.0, 0.0]
            seq.insert(0, ('抬臂起势', lift_q, None, min(15, seq[0][3]), 0.0))
        prev = list(cur_q)
        for _, target, _, _, _ in seq:
            mz, _ = segment_min_z(prev, target)
            require(mz >= floor_z, '动作序列中存在过低或可能刮擦桌面的路径，已拦截。请调高姿态高度后重试。')
            prev = target
        loops_total = max(1, min(10, int(loops)))
        if loops_total > 1 and len(seq) > 1:
            mz_loop, _ = segment_min_z(seq[-1][1], seq[0][1])
            require(mz_loop >= floor_z, '循环回跳路径过低，可能刮擦桌面，已拦截。')
        now = time.monotonic()
        plan: dict[str, Any] = dict(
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

    def _stage_text(self) -> str:
        if not self.pending:
            return ''
        mode = self.pending['mode']
        if mode == 'jog':
            return ''
        if mode == 'move':
            return f"J{self.pending['joint'] + 1} → {self.pending['target']:.1f}°"
        if mode in ('sim_move', 'cart_move'):
            return self.pending.get('label', '移动中')
        if mode == 'grip_move':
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

    def preview_cartesian(self, body: dict[str, Any]) -> dict[str, Any]:
        """Read-only IK and tabletop-clearance preview for Cartesian control & vision targeting."""
        prof = self._profile()
        if prof['dof'] != 6:
            return {'ok': False, 'error': '当前型号非 6 轴 PiPER X，暂不支持末端笛卡尔逆解。'}
        raw_q = body.get('q')
        if (
            isinstance(raw_q, list)
            and len(raw_q) >= 6
            and all(type(v) in (int, float) and math.isfinite(v) for v in raw_q[:6])
        ):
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
            if not (
                isinstance(target, list)
                and len(target) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in target)
            ):
                return {'ok': False, 'error': '目标位姿需为 6 个有效数值 [X,Y,Z,Rx,Ry,Rz]。'}
        elif delta is not None:
            if not (
                isinstance(delta, list)
                and len(delta) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in delta)
            ):
                return {'ok': False, 'error': '位姿增量需为 6 个有效数值。'}
        else:
            return {'ok': False, 'error': '未提供目标位姿或增量。'}
        max_jump = body.get('max_jump_deg', 65.0)
        if not (type(max_jump) in (int, float) and math.isfinite(max_jump) and 5.0 <= max_jump <= 180.0):
            max_jump = 65.0
        ik = solve_pose_ik(
            cur_q,
            target_pose=target,
            delta=delta,
            ref=ref,
            limits=prof['limits'],
            max_jump_deg=float(max_jump),
        )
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
        min_z_mm, _ = segment_min_z(cur_q, ik['q'])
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

    def _start_go_zero(self, mode: str) -> None:
        assert self.hw is not None
        self.data = self.hw.ensure_enabled()
        require(
            self.data['enabled'] == 6 and (not self.data['fault'] or self.data.get('recoverable')),
            '尚未确认全部使能，请查看反馈后再重试。',
        )
        raw_wps, min_z = plan_safe_home(self.data['q'])
        start_z = fk_min_z(self.data['q'])
        require(
            min_z >= min(start_z - 15.0, 15.0),
            '当前姿态过低且自动回零路径存在刮擦桌面风险，已拦截自动复位；请先手动抬高机械臂后再试。',
        )
        waypoints = [(label, wp, HOME_SPEED) for label, wp in raw_wps]
        if mode == 'disconnect':
            if len(waypoints) == 1 and max(abs(a) for a in self.data['q']) < 1.0:
                waypoints = []
            waypoints.append(('腕部软着陆停放', PARK_POSE.copy(), PARK_SPEED))
        now = time.monotonic()
        width = self.data['width']
        plan: dict[str, Any] = dict(
            mode=mode,
            waypoints=waypoints,
            step=0,
            phase='move',
            started=now,
            deadline=now + 25.0,
            grip_deadline=now + 1.5,
            grip_zero=width is not None,
        )
        self.unlocked = False
        self.homing = mode == 'home'
        self.disconnecting = mode == 'disconnect'
        self.pending = plan
        self.next_move = now + 0.8
        if width is not None and width > 2.0:
            self.hw.tool.move_gripper_m(value=0.0, force=0.5)
            plan['phase'] = 'grip'
            plan['deadline'] = now + 25.0
        else:
            if width is not None:
                self.hw.tool.move_gripper_m(value=0.0, force=0.5)
            self._send_plan_step(plan)

    def _advance_sequence(self, plan: dict[str, Any], now: float, sim: bool = False) -> None:
        is_final = plan['step'] == len(plan['waypoints']) - 1
        loops_total = plan.get('loops_total', 1)
        if not is_final:
            plan['step'] += 1
            if sim:
                plan['phase'] = 'move'
                plan['sim_ts'] = now
            else:
                self._send_plan_step(plan)
        elif plan.get('loop_idx', 0) + 1 < loops_total:
            plan['loop_idx'] = plan.get('loop_idx', 0) + 1
            plan['step'] = 0
            if sim:
                plan['phase'] = 'move'
                plan['sim_ts'] = now
            else:
                self._send_plan_step(plan)
        else:
            title = plan.get('title', '动作序列')
            self.pending = None
            self.notice = f'{title} 已完成'
            self.notice_id += 1
            self.rev += 1

    def _tick_hw_pending(self, d: dict[str, Any]) -> None:
        plan = self.pending
        assert plan is not None
        hard_fault = bool(d['fault']) and not (plan['mode'] in ('home', 'disconnect') and d.get('recoverable'))
        if d['q'] is None or hard_fault or d['enabled'] != 6:
            self.lock()
            return
        now = time.monotonic()
        if plan['phase'] == 'grip':
            if d['width'] is None or d['width'] <= 2.0 or now >= plan['grip_deadline']:
                self._send_plan_step(plan)
            return
        if plan['phase'] == 'dwell':
            if now >= plan.get('dwell_until', 0.0):
                self._advance_sequence(plan, now, sim=False)
            return
        if plan['mode'] == 'grip_move':
            tw = plan['target_width']
            cw = d['width']
            # Software speed ramp for AgileX gripper (CAN 0x159 has no native velocity field)
            cmd_w = plan.get('cmd_width')
            ramp_spd = float(plan.get('speed_mm_s') or 0.0)
            if cmd_w is not None and ramp_spd > 0.0 and abs(cmd_w - tw) > 0.05:
                dt = max(0.0, now - plan.get('ramp_ts', now))
                plan['ramp_ts'] = now
                step_w = ramp_spd * dt
                if step_w > 0.01:
                    cmd_w = tw if abs(tw - cmd_w) <= step_w else cmd_w + math.copysign(step_w, tw - cmd_w)
                    plan['cmd_width'] = cmd_w
                    self.hw.tool.move_gripper_m(value=cmd_w / 1000.0, force=0.5)
                plan['still_since'] = now
                if now > plan['deadline']:
                    self.pending = None
                    self.notice = '夹爪已停稳（可能受阻或已达物理限位）'
                    self.notice_id += 1
                    self.rev += 1
                return
            if cw is None or abs(cw - tw) <= 1.8:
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
            return

        _, target, _ = plan['waypoints'][plan['step']]
        is_final = plan['step'] == len(plan['waypoints']) - 1
        if plan['mode'] in ('jog', 'move', 'cart_move'):
            err_all = max(abs(a - b) for a, b in zip(d['q'], target))
            if plan['mode'] == 'cart_move':
                err_j = err_all
                arrived = (not d['moving']) and err_all < 1.0
            else:
                j_idx = plan['joint']
                err_j = abs(d['q'][j_idx] - target[j_idx])
                arrived = (not d['moving']) and err_j < 0.55 and err_all < 1.2
            if not arrived:
                vel = d.get('max_vel')
                still = (not d['moving']) or (vel is not None and vel < 0.03)
                if still and now >= plan['started'] + 0.5:
                    if plan['still_since'] is None:
                        plan['still_since'] = now
                    elif now - plan['still_since'] >= 0.4:
                        arrived = True
                        if err_j >= 0.8:
                            lbl = (
                                plan.get('label', '目标位姿')
                                if plan['mode'] == 'cart_move'
                                else f'J{plan["joint"] + 1}'
                            )
                            self.notice = f'{lbl} 已停稳（目标未完全到达，可能触及机械臂内部限位）'
                            self.notice_id += 1
                else:
                    plan['still_since'] = None
        elif not is_final:
            tol = 2.4 if plan['mode'] == 'seq' else 2.0
            arrived = max(abs(a - b) for a, b in zip(d['q'], target)) < tol
        else:
            tol = 1.5 if plan['mode'] == 'seq' else 0.6
            joints_ok = (not d['moving']) and max(abs(a - b) for a, b in zip(d['q'], target)) < tol
            grip_ok = (
                not plan['grip_zero']
                or d['width'] is None
                or d['width'] <= 2.0
                or now >= plan['started'] + 2.5
            )
            arrived = joints_ok and grip_ok

        if arrived:
            if plan['mode'] == 'seq':
                dwells = plan.get('dwells') or []
                dw = dwells[plan['step']] if plan['step'] < len(dwells) else 0.0
                if dw > 0.0:
                    plan['phase'] = 'dwell'
                    plan['dwell_until'] = now + dw
                    self.rev += 1
                else:
                    self._advance_sequence(plan, now, sim=False)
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

    def _tick_sim_pending(self) -> None:
        plan = self.pending
        assert plan is not None
        now = time.monotonic()
        if plan['phase'] == 'dwell':
            if now >= plan.get('dwell_until', 0.0):
                self._advance_sequence(plan, now, sim=True)
            return
        dt = min(0.25, max(0.01, now - plan.get('sim_ts', now)))
        plan['sim_ts'] = now
        _, target, speed = plan['waypoints'][plan['step']]
        step_lim = max(22.0, speed * 3.8) * dt
        cur_q = self.data['q']
        nxt_q = [
            t if abs(t - a) <= step_lim else a + math.copysign(step_lim, t - a)
            for a, t in zip(cur_q, target)
        ]
        self.data['q'] = nxt_q
        widths = plan.get('widths')
        if widths and widths[plan['step']] is not None:
            tw = float(widths[plan['step']])
            cw = float(self.data['width'])
            w_step = 55.0 * dt
            self.data['width'] = tw if abs(tw - cw) <= w_step else cw + math.copysign(w_step, tw - cw)
        if max(abs(a - b) for a, b in zip(nxt_q, target)) < 0.25:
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
                else:
                    self._advance_sequence(plan, now, sim=True)
            else:
                self.pending = None
                self.rev += 1

    def _compute_driver_warnings(self) -> list[str]:
        warnings: list[str] = []
        for row in self.data.get('drivers') or []:
            j = row.get('joint')
            mt = row.get('motor_temp')
            dt_c = row.get('driver_temp')
            volt = row.get('voltage')
            cur = row.get('current')
            if mt is not None and mt >= MOTOR_TEMP_WARN_C:
                warnings.append(f'J{j} 电机温度偏高 ({mt:.0f}℃)')
            if dt_c is not None and dt_c >= DRIVER_TEMP_WARN_C:
                warnings.append(f'J{j} 驱动温度偏高 ({dt_c:.0f}℃)')
            if volt is not None and volt < VOLTAGE_LOW_WARN_V:
                warnings.append(f'J{j} 供电电压偏低 ({volt:.1f}V)')
            if cur is not None and abs(cur) >= CURRENT_HIGH_WARN_A:
                warnings.append(f'J{j} 电流偏大 ({cur:.2f}A)')
        return warnings

    def refresh(self) -> dict[str, Any]:
        """Poll hardware or step simulation, advance pending plans, and return a full UI state snapshot."""
        if self.hw:
            try:
                self.data = self.hw.read()
            except Exception as exc:
                self.lock()
                self.data = dict(
                    q=None,
                    width=None,
                    fault=str(exc),
                    recoverable=False,
                    moving=True,
                    max_vel=None,
                    enabled=None,
                    fw=self.hw.firmware,
                )
            d = self.data
            if self.unlocked and (d['fault'] or d['enabled'] != 6 or time.monotonic() - self.last_seen > 2):
                self.lock()
            if self.pending:
                self._tick_hw_pending(d)
            if self.hw and self.timeout_fault:
                d['fault'] = self.timeout_fault
                d['recoverable'] = True
        elif self.pending and self.pending['mode'] in ('seq', 'sim_move'):
            self._tick_sim_pending()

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
            except Exception as exc:
                logger.debug('FK pose calculation skipped: %s', exc)

        return dict(
            **self.data,
            real=bool(self.hw),
            unlocked=self.unlocked,
            stopped=self.stopped,
            homed=self.homed,
            homing=self.homing,
            disconnecting=self.disconnecting,
            playing=playing,
            stage=self._stage_text(),
            notice=self.notice,
            notice_id=self.notice_id,
            rev=self.rev,
            limits=prof['limits'],
            model=prof['id'],
            model_name=prof['name'],
            dof=prof['dof'],
            joint_names=prof['names'],
            min_z_mm=min_z,
            flange_pose_eff=flange,
            tcp_pose_eff=tcp_pose,
            driver_warnings=self._compute_driver_warnings(),
            demos=DEMO_CATALOG,
            waiting=bool(self.pending),
        )

    # ---- Command Handlers -------------------------------------------------

    def _cmd_set_model(self, body: dict[str, Any]) -> None:
        require(not self.hw, '真机连接期间不可切换机械臂型号，请先断开连接。')
        m = body.get('model')
        require(m in ARM_PROFILES, '未知机械臂型号。')
        self.model = str(m)
        self.reset_sim()

    def _cmd_connect(self, body: dict[str, Any]) -> None:
        require(not self.hw and body.get('confirm') is True, '请先确认连接条件。')
        req_model = body.get('model') or self.model
        if req_model in ARM_PROFILES:
            self.model = str(req_model)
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
        self.next_move = 0.0

    def _cmd_disconnect(self, body: dict[str, Any]) -> None:
        require(self.hw and body.get('confirm') is True, '请确认断开设备。')
        if body.get('reset', True) is False:
            self.lock()
            self._finish_disconnect(disable=False)
            return
        require(not self.stopped, '机械臂已停止，无法自动回零复位；请核对现场后选择「直接断开」。')
        state = self.refresh()
        require(
            not state['fault'] or state.get('recoverable'),
            state['fault'] + ' 如需断开请选择「直接断开」。',
        )
        require(not state['moving'] and not self.pending, '请等待当前运动结束，或选择「直接断开」。')
        q_now = state['q']
        already_parked = (
            q_now is not None
            and (state['width'] is None or state['width'] <= 2.0)
            and (
                (
                    state['enabled'] == 0
                    and abs(q_now[0]) < 10
                    and q_now[1] < 5
                    and q_now[2] > -5
                    and q_now[3] >= 28
                )
                or max(abs(a - b) for a, b in zip(q_now, PARK_POSE)) < 2.0
            )
        )
        if already_parked:
            self.lock()
            self._finish_disconnect(
                disable=state['enabled'] != 0,
                soft_target=q_now if state['enabled'] == 6 else None,
            )
            return
        self.timeout_fault = ''
        self._start_go_zero('disconnect')
        self.rev += 1

    def _cmd_demo(self, body: dict[str, Any], state: dict[str, Any]) -> None:
        if self.hw:
            require(body.get('confirm') is True, '真机演示前请先确认安全条件。')
        name = body.get('name')
        speed = body.get('speed', 15)
        require(type(speed) in (int, float) and 5 <= speed <= 25, '演示速度需在 5% 至 25% 之间。')
        title, steps = build_demo(name, speed)
        require(steps is not None and title is not None, '未知演示剧本。')
        assert title is not None and steps is not None
        self._start_sequence(title, steps, state['q'])
        self.rev += 1

    def _cmd_move_joint(self, body: dict[str, Any], state: dict[str, Any]) -> None:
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
            require(segment_min_z(cur_q, target_q)[0] >= floor_z, '该目标角度路径过低，存在刮擦桌面风险，已拦截。')
        spd = int(speed)
        now = time.monotonic()
        if self.hw:
            self.hw.robot.set_speed_percent(spd)
            self.hw.robot.move_j([math.radians(a) for a in target_q])
            self.pending = dict(
                mode='move',
                waypoints=[('精准移动', target_q, spd)],
                step=0,
                joint=i,
                target=target_q[i],
                still_since=None,
                phase='move',
                started=now,
                deadline=now + min(22.0, max(6.0, travel / 2.5 + 4.0)),
                grip_deadline=now,
                grip_zero=False,
            )
        else:
            self.pending = dict(
                mode='sim_move',
                waypoints=[('模拟移动', target_q, spd)],
                step=0,
                label=f'J{i + 1} → {target_q[i]:.1f}°',
                phase='move',
                started=now,
                sim_ts=now,
                deadline=now + 10.0,
                grip_deadline=now,
                grip_zero=False,
            )
        self.next_move = time.monotonic() + (0.25 if self.hw else 0.0)
        self.rev += 1

    def _start_gripper_ramp(self, target_width: float, cur_width: float, speed_mm_s: float = 15.0) -> None:
        assert self.hw is not None
        spd = max(5.0, min(100.0, float(speed_mm_s)))
        travel = abs(target_width - cur_width)
        now = time.monotonic()
        init_step = min(travel, max(1.0, spd * 0.08))
        cmd_w = target_width if travel <= init_step else cur_width + math.copysign(init_step, target_width - cur_width)
        self.hw.tool.move_gripper_m(value=cmd_w / 1000.0, force=0.5)
        self.pending = dict(
            mode='grip_move',
            waypoints=[],
            step=0,
            target_width=target_width,
            cmd_width=cmd_w,
            speed_mm_s=spd,
            ramp_ts=now,
            last_w=cur_width,
            still_since=now,
            phase='move',
            started=now,
            deadline=now + max(4.0, travel / spd + 3.0),
            grip_deadline=now,
            grip_zero=False,
        )

    def _cmd_set_gripper(self, body: dict[str, Any], state: dict[str, Any]) -> None:
        w = body.get('width')
        require(state['width'] is not None, '请检查夹爪反馈和宽度模式。')
        require(type(w) in (int, float) and math.isfinite(w), '夹爪目标宽度无效。')
        raw_spd = body.get('speed')
        width = max(0.0, min(100.0, float(w)))
        if abs(width - state['width']) < 0.2:
            self.rev += 1
            return
        if self.hw:
            if raw_spd is not None:
                require(type(raw_spd) in (int, float) and math.isfinite(raw_spd) and 5.0 <= raw_spd <= 100.0,
                        '夹爪速度需在 5 至 100 mm/s 之间。')
                self._start_gripper_ramp(width, float(state['width']), float(raw_spd))
            else:
                self._start_gripper_ramp(width, float(state['width']), 15.0)
        else:
            self.data['width'] = round(width, 1)
        self.next_move = time.monotonic() + (0.25 if self.hw else 0.0)
        self.rev += 1

    def _cmd_move_cartesian(self, body: dict[str, Any], state: dict[str, Any]) -> None:
        prof = self._profile()
        require(prof['dof'] == 6, '当前型号非 6 轴 PiPER X，暂不支持末端笛卡尔控制。')
        ref = str(body.get('ref') or 'tcp')
        require(ref in ('tcp', 'flange'), '参考坐标系无效。')
        speed = body.get('speed', 10)
        require(type(speed) in (int, float) and 5 <= speed <= 20, '移动速度需在 5% 至 20% 之间。')
        target = body.get('target')
        delta = body.get('delta')
        if target is not None:
            require(
                isinstance(target, list)
                and len(target) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in target),
                '目标位姿无效。',
            )
        elif delta is not None:
            require(
                isinstance(delta, list)
                and len(delta) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in delta),
                '位姿增量无效。',
            )
        else:
            raise Refused('未提供目标位姿或增量。')
        cur_q = list(state['q'])
        max_jump = body.get('max_jump_deg', 65.0)
        if not (type(max_jump) in (int, float) and math.isfinite(max_jump) and 5.0 <= max_jump <= 180.0):
            max_jump = 65.0
        ik = solve_pose_ik(
            cur_q,
            target_pose=target,
            delta=delta,
            ref=ref,
            limits=prof['limits'],
            max_jump_deg=float(max_jump),
        )
        require(ik['ok'], ik['error'])
        target_q = ik['q']
        jump = max(abs(a - b) for a, b in zip(target_q, cur_q))
        if jump < 0.05:
            self.rev += 1
            return
        floor_z = min(fk_min_z(cur_q) - 15.0, 20.0)
        require(segment_min_z(cur_q, target_q)[0] >= floor_z, '该末端目标路径过低，存在刮擦桌面风险，已拦截。')
        spd = int(speed)
        label = str(body.get('label') or '末端移动')[:20]
        now = time.monotonic()
        if self.hw:
            self.hw.robot.set_speed_percent(spd)
            self.hw.robot.move_j([math.radians(a) for a in target_q])
            self.pending = dict(
                mode='cart_move',
                waypoints=[(label, target_q, spd)],
                step=0,
                label=label,
                still_since=None,
                phase='move',
                started=now,
                deadline=now + min(22.0, max(6.0, jump / 2.5 + 4.0)),
                grip_deadline=now,
                grip_zero=False,
            )
        else:
            self.pending = dict(
                mode='sim_move',
                waypoints=[(label, target_q, spd)],
                step=0,
                label=label,
                phase='move',
                started=now,
                sim_ts=now,
                deadline=now + 10.0,
                grip_deadline=now,
                grip_zero=False,
            )
        self.next_move = time.monotonic() + (0.25 if self.hw else 0.0)
        self.rev += 1

    def _cmd_play(self, body: dict[str, Any], state: dict[str, Any]) -> None:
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
            require(
                isinstance(q_item, list)
                and len(q_item) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in q_item),
                f'第 {idx + 1} 个姿态角度无效。',
            )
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
            require(
                type(d_item) in (int, float) and math.isfinite(d_item) and 0.0 <= d_item <= 10.0,
                f'第 {idx + 1} 步停顿时间需在 0 至 10 秒之间。',
            )
            label = str(item.get('name') or f'姿态 {idx + 1}')[:20]
            parsed.append((label, [float(v) for v in q_item], w_item, step_spd, float(d_item)))
        title = str(body.get('title') or (parsed[0][0] if len(parsed) == 1 else '姿态书签序列'))[:24]
        self._start_sequence(title, parsed, state['q'], loops=loops)
        self.rev += 1

    def read_live_snapshot(self, max_age_s: float = 0.08) -> dict[str, Any]:
        """Return a thread-safe shallow copy of telemetry, refreshing hardware when stale."""
        now = time.monotonic()
        if self.hw and (now - self.last_seen) >= max_age_s:
            try:
                self.data = self.hw.read()
                self.last_seen = now
            except Exception as exc:
                logger.debug('Live snapshot hardware read failed: %s', exc)
        d = dict(self.data or {})
        q = list(d['q']) if d.get('q') else None
        return {
            'real': bool(self.hw),
            'model': self.model,
            'fw': d.get('fw') or '',
            'q': q,
            'width': d.get('width'),
            'flange_pose': list(d['flange_pose']) if d.get('flange_pose') else None,
        }

    def _cmd_jog_or_grip(self, action: str, body: dict[str, Any], state: dict[str, Any]) -> None:
        delta = body.get('delta')
        require(type(delta) in (int, float) and math.isfinite(delta), '步长无效。')
        if action == 'jog':
            prof = self._profile()
            dof = prof['dof']
            i = body.get('joint')
            require(type(i) is int and 0 <= i < dof and abs(delta) in (0.5, 1, 2), '关节或步长无效。')
            cur_q = list(state['q'])
            q = cur_q.copy()
            q[i] += float(delta)
            require(all(math.isfinite(a) for a in q), '目标角度无效。')
            # Enforce tabletop clearance for 6-DOF arms without blocking upward recovery from low poses.
            # Note: small angle overshoot past nominal LIMITS is intentionally left to the arm firmware
            # (matching real hardware calibration tolerances & test_limits_stop).
            if dof == 6:
                cur_z = fk_min_z(cur_q)
                nxt_z = fk_min_z(q)
                seg_z, _ = segment_min_z(cur_q, q)
                if seg_z < 20.0 and nxt_z < cur_z:
                    raise Refused(f'J{i + 1} 点动方向将降低离地高度至 {seg_z:.0f} mm，存在刮擦桌面风险，已拦截。')
            if self.hw:
                self.hw.robot.set_speed_percent(5)
                self.hw.robot.move_j([math.radians(a) for a in q])
                now = time.monotonic()
                self.pending = dict(
                    mode='jog',
                    waypoints=[('点动', q, 5)],
                    step=0,
                    joint=i,
                    target=q[i],
                    still_since=None,
                    phase='move',
                    started=now,
                    deadline=now + 6.0,
                    grip_deadline=now,
                    grip_zero=False,
                )
            else:
                self.data['q'] = q
        elif action == 'grip':
            require(state['width'] is not None, '请检查夹爪反馈和宽度模式。')
            require(abs(delta) in (1, 2, 5, 10), '夹爪微调步长无效（仅支持 1 / 2 / 5 / 10 mm）。')
            raw_spd = body.get('speed')
            width = min(100, max(0, state['width'] + delta))
            require(width != state['width'], '夹爪已到限位。')
            if self.hw:
                if raw_spd is not None:
                    require(type(raw_spd) in (int, float) and math.isfinite(raw_spd) and 5.0 <= raw_spd <= 100.0,
                            '夹爪速度需在 5 至 100 mm/s 之间。')
                    self._start_gripper_ramp(float(width), float(state['width']), float(raw_spd))
                else:
                    self.hw.tool.move_gripper_m(value=width / 1000.0, force=0.5)
            else:
                self.data['width'] = width
        else:
            raise Refused('未知操作。')
        self.next_move = time.monotonic() + (0.25 if self.hw else 0.0)
        self.rev += 1

    def command(self, action: str, body: dict[str, Any]) -> None:
        """Validate safety interlocks and execute a single explicit arm command."""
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
                    self.next_move = time.monotonic() + 0.4
                self.rev += 1
            return

        require(body.get('rev') == self.rev, '设备状态已改变，请刷新后重试。')
        lifecycle_handlers: dict[str, Callable[[dict[str, Any]], None]] = {
            'set_model': self._cmd_set_model,
            'connect': self._cmd_connect,
            'disconnect': self._cmd_disconnect,
        }
        if action in lifecycle_handlers:
            lifecycle_handlers[action](body)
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
        require(
            not state['moving'] and not self.pending and time.monotonic() >= self.next_move,
            '请等待运动结束后再操作。',
        )

        if action == 'home':
            require(body.get('confirm') is True, '请先确认安全条件再执行归零。')
            self.timeout_fault = ''
            if self.hw:
                self._start_go_zero('home')
            else:
                self.data['q'] = HOME_POSE.copy()
                self.data['width'] = 0.0
                self.homed, self.homing, self.unlocked = True, False, True
            self.rev += 1
            return
        if action == 'enable':
            require(body.get('confirm') is True and not self.unlocked, '请先确认安全条件。')
            require(self.homed, '请先执行全部归零，再解锁后续操作。')
            if self.hw:
                self.data = self.hw.ensure_enabled()
                require(
                    self.data['enabled'] == 6 and not self.data['fault'] and not self.data['moving'],
                    '尚未确认全部使能，请查看反馈后再确认解锁。',
                )
            self.unlocked = True
            self.rev += 1
            return
        if action == 'disable':
            require(self.hw and body.get('confirm') is True, '请先托稳机械臂并确认。')
            self.homed = False
            self.lock()
            self.hw.robot.disable()
            self.rev += 1
            return

        require(self.homed, '请先执行全部归零，再进行点动操作。')
        require(self.unlocked and state['enabled'] == self._profile()['dof'], '请先使能并解锁。')
        motion_handlers: dict[str, Callable[[dict[str, Any], dict[str, Any]], None]] = {
            'demo': self._cmd_demo,
            'move_joint': self._cmd_move_joint,
            'set_gripper': self._cmd_set_gripper,
            'move_cartesian': self._cmd_move_cartesian,
            'play': self._cmd_play,
        }
        if action in motion_handlers:
            motion_handlers[action](body, state)
            return
        self._cmd_jog_or_grip(action, body, state)


__all__ = ['Controller']
