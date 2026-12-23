"""Workstation HTTP server, declarative RPC action router, and graceful hardware shutdown."""
from __future__ import annotations

from http.server import ThreadingHTTPServer
import secrets
import threading
import time
from typing import Any, Callable

from core.config import TICKET_TTL_S
from core.errors import DepthError, RecorderError, Refused
from core.logging_setup import get_logger
from hardware.arm_driver import detect_arm_hardware
from hardware.depth_camera import DepthCamera
from server.http_handler import Handler
from services.controller import Controller
from services.hand_eye import (
    calibrate_multi_point,
    calibrate_touch_offset,
    cam_to_base,
    load_hand_eye,
    plan_vision_target,
    save_hand_eye,
)
from services.recorder import DatasetRecorder

logger = get_logger('server.station')

SHUTDOWN_ALLOWED: tuple[str, ...] = ('state', 'stop', 'lock', 'depth_status', 'detect_arm')


class Station(ThreadingHTTPServer):
    """Local-only workstation coordinating arm controller, depth camera, recorder, and HTTP API."""

    def __init__(self) -> None:
        super().__init__(('127.0.0.1', 0), Handler)
        self.origin: str = 'http://127.0.0.1:%d' % self.server_port
        self.secret: str = secrets.token_urlsafe()
        self.controller = Controller()
        self.depth = DepthCamera()
        self.recorder = DatasetRecorder()
        self.gate = threading.RLock()
        self.tickets: dict[str, float] = {}
        self.last_visit: float = time.monotonic()
        self.shutting_down: bool = False
        self._shutdown_mode: str | None = None
        self._shutdown_evt = threading.Event()
        self._abort_evt = threading.Event()

        self._gated_util_routes: dict[str, Callable[[dict[str, Any]], Any]] = {
            'detect_arm': self._act_detect_arm,
            'preview_pose': self._act_preview_pose,
            'hand_eye_get': self._act_hand_eye_get,
            'hand_eye_set': self._act_hand_eye_set,
            'hand_eye_calibrate_touch': self._act_hand_eye_calibrate_touch,
            'hand_eye_calibrate_multi': self._act_hand_eye_calibrate_multi,
            'vision_plan_target': self._act_vision_plan_target,
            'rec_status': self._act_rec_status,
            'rec_snapshot': self._act_rec_snapshot,
            'rec_start': self._act_rec_start,
            'rec_stop': self._act_rec_stop,
            'rec_delete': self._act_rec_delete,
        }
        self._camera_util_routes: dict[str, Callable[[dict[str, Any]], Any]] = {
            'depth_status': self._act_depth_status,
            'depth_start': self._act_depth_start,
            'depth_stop': self._act_depth_stop,
            'depth_measure': self._act_depth_measure,
        }

    # ---- Gated utility action handlers ------------------------------------

    def _act_detect_arm(self, _req: dict[str, Any]) -> dict[str, Any]:
        return detect_arm_hardware(self.controller.hw, self.controller.model)

    def _act_preview_pose(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.controller.preview_cartesian(req)

    def _act_hand_eye_get(self, _req: dict[str, Any]) -> dict[str, Any]:
        return load_hand_eye()

    def _act_hand_eye_set(self, req: dict[str, Any]) -> dict[str, Any]:
        return save_hand_eye(req.get('config') or req)

    def _act_hand_eye_calibrate_touch(self, req: dict[str, Any]) -> dict[str, Any]:
        q_touch = req.get('q_touch') or self.controller.data.get('q')
        res = calibrate_touch_offset(req.get('q_obs'), req.get('cam_xyz_mm'), q_touch)
        if res.get('ok') and req.get('apply', True):
            res['config'] = save_hand_eye(res['config'])
        return res

    def _act_hand_eye_calibrate_multi(self, req: dict[str, Any]) -> dict[str, Any]:
        res = calibrate_multi_point(req.get('samples') or [])
        if res.get('ok') and req.get('apply', True):
            res['config'] = save_hand_eye(res['config'])
        return res

    def _act_vision_plan_target(self, req: dict[str, Any]) -> dict[str, Any]:
        q_cur = self.controller.data.get('q')
        cfg = load_hand_eye()
        t_base = req.get('target_base_mm')
        cam_xyz = req.get('cam_xyz_mm')
        if t_base is None:
            if cam_xyz is None:
                return {'ok': False, 'error': '未提供目标相机坐标或基座坐标。'}
            q_obs = req.get('q_obs') or q_cur
            try:
                tf = cam_to_base(q_obs, cam_xyz, cfg)
            except ValueError as exc:
                return {'ok': False, 'error': str(exc)}
            t_base = tf['base_xyz_mm']
        out = plan_vision_target(
            q_cur,
            t_base,
            cfg=cfg,
            mode=str(req.get('mode') or 'approach'),
            attitude=str(req.get('attitude') or 'auto'),
            approach_mm=req.get('approach_mm'),
            grasp_width_mm=float(req.get('grasp_width_mm', 10.0)),
            open_width_mm=float(req.get('open_width_mm', 75.0)),
            speed=float(req.get('speed', 10)),
        )
        if cam_xyz is not None:
            out['cam_xyz_mm'] = cam_xyz
        return out

    def _act_rec_status(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.recorder.status(include_sessions=bool(req.get('list', True)))

    def _act_rec_snapshot(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.recorder.capture_snapshot(
            self.controller,
            self.depth,
            task=str(req.get('task') or ''),
            save_ply=bool(req.get('save_ply', False)),
            gate=self.gate,
        )

    def _act_rec_start(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.recorder.start_episode(
            self.controller,
            self.depth,
            task=str(req.get('task') or ''),
            hz=float(req.get('hz', 5.0)),
            save_images=bool(req.get('save_images', True)),
            gate=self.gate,
        )

    def _act_rec_stop(self, _req: dict[str, Any]) -> dict[str, Any]:
        return self.recorder.stop_episode()

    def _act_rec_delete(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.recorder.delete_session(str(req.get('session_id') or ''))

    # ---- Camera utility action handlers -----------------------------------

    def _act_depth_status(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.depth.status(scan=bool(req.get('scan')))

    def _act_depth_start(self, req: dict[str, Any]) -> dict[str, Any]:
        return self.depth.start(
            align=str(req.get('align') or 'sw'),
            enable_color=bool(req.get('enable_color', True)),
            enable_depth=bool(req.get('enable_depth', True)),
            enable_ir=bool(req.get('enable_ir', True)),
        )

    def _act_depth_stop(self, _req: dict[str, Any]) -> dict[str, Any]:
        self.depth.stop()
        return self.depth.status(scan=False)

    def _act_depth_measure(self, req: dict[str, Any]) -> dict[str, Any]:
        radius = req.get('radius', 2)
        return self.depth.measure(
            u=req.get('u'),
            v=req.get('v'),
            nx=req.get('nx'),
            ny=req.get('ny'),
            radius=int(radius) if isinstance(radius, (int, float)) else 2,
        )

    # ---- Shutdown & Lifecycle ---------------------------------------------

    def request_shutdown(self, mode: str = 'safe') -> None:
        if self.shutting_down or self._shutdown_evt.is_set():
            self._abort_evt.set()
            return
        self._shutdown_mode = mode
        self._shutdown_evt.set()

    def _force_close_hw(self, estop: bool = False) -> None:
        with self.gate:
            c = self.controller
            if c.hw:
                if estop:
                    try:
                        c.command('stop', {})
                    except Exception as exc:
                        logger.warning('Emergency stop during force close raised: %s', exc)
                else:
                    c.lock()
                try:
                    c.hw.close()
                except Exception as exc:
                    logger.debug('Hardware close raised: %s', exc)
                c.hw = None
                c.reset_sim()

    def _wait_step(self, tick_http: bool) -> None:
        if tick_http:
            prev_timeout = self.timeout
            self.timeout = 0.08
            try:
                self.handle_request()
            except Exception:
                time.sleep(0.08)
            finally:
                self.timeout = prev_timeout
        else:
            time.sleep(0.1)

    def safe_shutdown(
        self,
        park: bool = True,
        on_status: Callable[..., Any] | None = print,
        abort_event: threading.Event | None = None,
        timeout: float = 45.0,
        tick_http: bool = False,
    ) -> str:
        """Flush recordings, stop camera streams, and safely park/disconnect the arm."""

        def emit(msg: str) -> None:
            if on_status:
                try:
                    on_status(msg, flush=True)
                except TypeError:
                    on_status(msg)

        abort = abort_event if abort_event is not None else self._abort_evt
        self.shutting_down = True

        try:
            if self.recorder.status(include_sessions=False).get('recording'):
                self.recorder.stop_episode()
                emit('[安全停机] 已结束并保存当前数据集录包。')
        except Exception as exc:
            logger.warning('Failed to stop active episode during shutdown: %s', exc)

        try:
            was_cam = bool(self.depth.status(scan=False).get('running'))
        except Exception:
            was_cam = False
        try:
            self.depth.stop()
        except Exception as exc:
            logger.debug('Depth stop during shutdown raised: %s', exc)
        if was_cam:
            emit('[安全停机] 已停止 Dabai 深度 / 红外相机流。')

        with self.gate:
            c = self.controller
            if not c.hw:
                emit('[安全停机] 未连接真机（模拟模式），已安全退出。')
                return 'sim_closed'
            if not park:
                try:
                    c.command('disconnect', {'confirm': True, 'reset': False, 'rev': c.rev})
                except Exception:
                    self._force_close_hw(estop=False)
                emit('[安全停机] 已直接断开 CAN 通信（未移动机械臂）。')
                return 'direct_closed'
            try:
                st = c.refresh()
            except Exception as exc:
                emit(f'[安全停机] 读取状态异常（{exc}），直接关闭 CAN 通信。')
                self._force_close_hw(estop=False)
                return 'fault_closed'
            if st['stopped'] or (st['fault'] and not st.get('recoverable')):
                reason = '已处于急停状态' if st['stopped'] else f"存在故障：{st['fault']}"
                emit(f'[安全停机] {reason}，跳过自动移动，直接关闭 CAN 通信。')
                self._force_close_hw(estop=False)
                return 'fault_closed'
            need_cancel = bool(c.pending and c.pending.get('mode') != 'disconnect')
            if need_cancel:
                emit('[安全停机] 正在停止当前动作并等待停稳…')
                try:
                    c.command('cancel', {})
                except Exception:
                    pass

        if need_cancel:
            cancel_deadline = time.monotonic() + 2.5
            while time.monotonic() < cancel_deadline:
                if abort.is_set():
                    self._force_close_hw(estop=True)
                    emit('[紧急中止] 已触发电子急停并强制断开退出！')
                    return 'aborted'
                with self.gate:
                    if not self.controller.hw:
                        return 'parked'
                    st = self.controller.refresh()
                    if not st['moving'] and not self.controller.pending:
                        break
                self._wait_step(tick_http)

        with self.gate:
            c = self.controller
            if not c.hw:
                return 'parked'
            if not c.disconnecting:
                try:
                    c.command('disconnect', {'confirm': True, 'reset': True, 'rev': c.rev})
                    emit('[安全停机] 已启动防刮擦归零、软着陆停放与失能断开（再次按 Ctrl+C 可紧急急停中止）…')
                except Refused as exc:
                    emit(f'[安全停机] 无法自动复位（{exc}），跳过自动移动，直接断开 CAN。')
                    self._force_close_hw(estop=False)
                    return 'fault_closed'
                except Exception as exc:
                    emit(f'[安全停机] 启动复位异常（{exc}），直接断开 CAN。')
                    self._force_close_hw(estop=False)
                    return 'fault_closed'

        deadline = time.monotonic() + timeout
        last_stage: str | None = None
        while True:
            if abort.is_set():
                self._force_close_hw(estop=True)
                emit('[紧急中止] 已触发电子急停并强制断开退出！')
                return 'aborted'
            with self.gate:
                c = self.controller
                if not c.hw:
                    emit('[安全停机] 机械臂已安全归零、失能并断开 CAN，程序退出完成。')
                    return 'parked'
                st = c.refresh()
                if not c.hw:
                    emit('[安全停机] 机械臂已安全归零、失能并断开 CAN，程序退出完成。')
                    return 'parked'
                stage = st.get('stage') or ''
                if stage and stage != last_stage:
                    last_stage = stage
                    emit(f'[安全停机] 阶段：{stage}')
                if st['fault'] and not st.get('recoverable'):
                    emit(f"[安全停机] 复位途中出现故障（{st['fault']}），已锁定并直接断开 CAN。")
                    self._force_close_hw(estop=False)
                    return 'fault_closed'
                if not st['disconnecting']:
                    emit('[安全停机] 复位状态已中断，已锁定并直接断开 CAN。')
                    self._force_close_hw(estop=False)
                    return 'fault_closed'
            if time.monotonic() > deadline:
                emit('[安全停机] 自动复位超时，已锁定并直接断开 CAN，请现场核实姿态。')
                self._force_close_hw(estop=False)
                return 'timeout'
            self._wait_step(tick_http)

    # ---- RPC Dispatch -----------------------------------------------------

    def dispatch(self, req: dict[str, Any]) -> Any:
        """Route a validated RPC payload to utility services or ticketed arm commands."""
        act = req['action']
        if self.shutting_down and act not in SHUTDOWN_ALLOWED:
            raise Refused('程序正在执行终端安全停机，已禁止新指令。')

        if act in self._gated_util_routes:
            with self.gate:
                self.last_visit = time.monotonic()
                try:
                    return self._gated_util_routes[act](req)
                except RecorderError as exc:
                    raise Refused(str(exc)) from exc

        if act in self._camera_util_routes:
            with self.gate:
                self.last_visit = time.monotonic()
            try:
                return self._camera_util_routes[act](req)
            except DepthError as exc:
                raise Refused(str(exc)) from exc

        with self.gate:
            self.last_visit = time.monotonic()
            c = self.controller
            try:
                if act != 'state':
                    if act not in ('stop', 'lock', 'cancel'):
                        if self.last_visit > self.tickets.get(req.get('ticket', ''), 0):
                            raise Refused('操作已过期，请检查当前状态后重试。')
                    self.tickets.clear()
                    c.command(act, req)
                state = c.refresh()
                self.tickets = {k: v for k, v in self.tickets.items() if v > self.last_visit}
                ticket = secrets.token_hex(12)
                self.tickets[ticket] = time.monotonic() + TICKET_TTL_S
                return dict(state, ticket=ticket)
            except Refused:
                raise
            except Exception:
                c.lock()
                raise


__all__ = ['Station', 'SHUTDOWN_ALLOWED']
