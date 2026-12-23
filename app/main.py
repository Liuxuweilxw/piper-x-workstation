"""Local-only Windows workstation. No camera frames or commands leave the PC."""
import json
import os
import secrets
import signal
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote, unquote

from arm import Controller, Refused, detect_arm_hardware
from depth import DepthCamera, DepthError
from hand_eye import calibrate_touch_offset, cam_to_base, load_hand_eye, plan_vision_target, save_hand_eye
from recorder import DatasetRecorder, RecorderError

WEB = Path(__file__).resolve().parent / 'web'
MIME = {'.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.svg': 'image/svg+xml'}
UTIL_ACTIONS = (
    'depth_status', 'depth_start', 'depth_stop', 'depth_measure',
    'detect_arm', 'preview_pose',
    'hand_eye_get', 'hand_eye_set', 'hand_eye_calibrate_touch', 'vision_plan_target',
    'rec_status', 'rec_snapshot', 'rec_start', 'rec_stop', 'rec_delete',
)
SHUTDOWN_ALLOWED = ('state', 'stop', 'lock', 'depth_status', 'detect_arm')


class Station(ThreadingHTTPServer):
    def __init__(self):
        super().__init__(('127.0.0.1', 0), Handler)
        self.origin = 'http://127.0.0.1:%d' % self.server_port
        self.secret = secrets.token_urlsafe()
        self.controller = Controller()
        self.depth = DepthCamera()
        self.recorder = DatasetRecorder()
        self.gate = threading.RLock()
        self.tickets = {}
        self.last_visit = time.monotonic()
        self.shutting_down = False
        self._shutdown_mode = None
        self._shutdown_evt = threading.Event()
        self._abort_evt = threading.Event()

    def request_shutdown(self, mode='safe'):
        if self.shutting_down or self._shutdown_evt.is_set():
            self._abort_evt.set()
            return
        self._shutdown_mode = mode
        self._shutdown_evt.set()

    def _force_close_hw(self, estop=False):
        with self.gate:
            c = self.controller
            if c.hw:
                if estop:
                    try:
                        c.command('stop', {})
                    except Exception:
                        pass
                else:
                    c.lock()
                try:
                    c.hw.close()
                except Exception:
                    pass
                c.hw = None
                c.reset_sim()

    def _wait_step(self, tick_http):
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

    def safe_shutdown(self, park=True, on_status=print, abort_event=None, timeout=45.0, tick_http=False):
        def emit(msg):
            if on_status:
                try:
                    on_status(msg, flush=True)
                except TypeError:
                    on_status(msg)

        abort = abort_event if abort_event is not None else self._abort_evt
        self.shutting_down = True

        # Flush any active dataset recording before stopping camera streams.
        try:
            if self.recorder.status(include_sessions=False).get('recording'):
                self.recorder.stop_episode()
                emit('[安全停机] 已结束并保存当前数据集录包。')
        except Exception:
            pass

        # Always release camera stream first so Windows Media Foundation / OpenNI handles free immediately.
        try:
            was_cam = bool(self.depth.status(scan=False).get('running'))
        except Exception:
            was_cam = False
        try:
            self.depth.stop()
        except Exception:
            pass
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
        last_stage = None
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

    def dispatch(self, req):
        act = req['action']
        if self.shutting_down and act not in SHUTDOWN_ALLOWED:
            raise Refused('程序正在执行终端安全停机，已禁止新指令。')
        if act in UTIL_ACTIONS:
            with self.gate:
                self.last_visit = time.monotonic()
                if act == 'detect_arm':
                    return detect_arm_hardware(self.controller.hw, self.controller.model)
                if act == 'preview_pose':
                    return self.controller.preview_cartesian(req)
                if act == 'hand_eye_get':
                    return load_hand_eye()
                if act == 'hand_eye_set':
                    return save_hand_eye(req.get('config') or req)
                if act == 'hand_eye_calibrate_touch':
                    q_touch = req.get('q_touch') or self.controller.data.get('q')
                    res = calibrate_touch_offset(req.get('q_obs'), req.get('cam_xyz_mm'), q_touch)
                    if res.get('ok') and req.get('apply', True):
                        res['config'] = save_hand_eye(res['config'])
                    return res
                if act == 'vision_plan_target':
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
                if act in ('rec_status', 'rec_snapshot', 'rec_start', 'rec_stop', 'rec_delete'):
                    try:
                        if act == 'rec_status':
                            return self.recorder.status(include_sessions=bool(req.get('list', True)))
                        if act == 'rec_snapshot':
                            return self.recorder.capture_snapshot(
                                self.controller,
                                self.depth,
                                task=str(req.get('task') or ''),
                                save_ply=bool(req.get('save_ply', False)),
                            )
                        if act == 'rec_start':
                            return self.recorder.start_episode(
                                self.controller,
                                self.depth,
                                task=str(req.get('task') or ''),
                                hz=float(req.get('hz', 5.0)),
                                save_images=bool(req.get('save_images', True)),
                            )
                        if act == 'rec_stop':
                            return self.recorder.stop_episode()
                        return self.recorder.delete_session(str(req.get('session_id') or ''))
                    except RecorderError as exc:
                        raise Refused(str(exc)) from exc
            try:
                if act == 'depth_status':
                    return self.depth.status(scan=bool(req.get('scan')))
                if act == 'depth_start':
                    return self.depth.start(
                        align=str(req.get('align') or 'sw'),
                        enable_color=bool(req.get('enable_color', True)),
                        enable_depth=bool(req.get('enable_depth', True)),
                        enable_ir=bool(req.get('enable_ir', True)),
                    )
                if act == 'depth_stop':
                    self.depth.stop()
                    return self.depth.status(scan=False)
                radius = req.get('radius', 2)
                return self.depth.measure(
                    u=req.get('u'),
                    v=req.get('v'),
                    nx=req.get('nx'),
                    ny=req.get('ny'),
                    radius=int(radius) if isinstance(radius, (int, float)) else 2,
                )
            except DepthError as exc:
                raise Refused(str(exc)) from exc
        with self.gate:
            self.last_visit = time.monotonic()
            c = self.controller
            try:
                if act != 'state':
                    if act not in ('stop', 'lock', 'cancel'):
                        if self.last_visit > self.tickets.get(req.get('ticket'), 0):
                            raise Refused('操作已过期，请检查当前状态后重试。')
                    self.tickets.clear()
                    c.command(act, req)
                state = c.refresh()
                self.tickets = {k: v for k, v in self.tickets.items() if v > self.last_visit}
                ticket = secrets.token_hex(12)
                self.tickets[ticket] = time.monotonic() + 1.5
                return dict(state, ticket=ticket)
            except Refused:
                raise
            except Exception:
                c.lock()
                raise


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, code, content, mime='application/json'):
        if not isinstance(content, bytes):
            content = json.dumps(content, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; frame-ancestors 'none'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; object-src 'none'; base-uri 'none'")
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def send_raw(self, code, content, mime, extra_headers=None):
        self.send_response(code)
        if code != 204:
            self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, str(v))
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        if content:
            self.wfile.write(content)

    def do_GET(self):
        s = self.server
        path = self.path.split('?', 1)[0]
        if path in ('/depth/color', '/depth/map', '/depth/ir'):
            if ('http://' + self.headers.get('Host', '') != s.origin
                    or self.headers.get('X-Session') != s.secret):
                return self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
            with s.gate:
                s.last_visit = time.monotonic()
            if path == '/depth/color':
                item = s.depth.get_color()
                if not item:
                    return self.send_raw(204, b'', 'application/octet-stream')
                data, mime, w, h, fid = item
                return self.send_raw(200, data, mime, {
                    'X-Frame-Id': fid,
                    'X-Width': w,
                    'X-Height': h,
                })
            if path == '/depth/ir':
                item = s.depth.get_ir()
                if not item:
                    return self.send_raw(204, b'', 'application/octet-stream')
                data, w, h, bits, fmt, fid = item
                return self.send_raw(200, data, 'application/octet-stream', {
                    'X-Frame-Id': fid,
                    'X-Width': w,
                    'X-Height': h,
                    'X-Bit-Depth': bits,
                    'X-Format': fmt,
                })
            item = s.depth.get_depth()
            if not item:
                return self.send_raw(204, b'', 'application/octet-stream')
            data, w, h, scale, aligned, intr, fid = item
            intr = intr or {}
            return self.send_raw(200, data, 'application/octet-stream', {
                'X-Frame-Id': fid,
                'X-Width': w,
                'X-Height': h,
                'X-Depth-Scale': f'{scale:.6f}',
                'X-Aligned': '1' if aligned else '0',
                'X-Fx': f"{float(intr.get('fx') or 0.0):.4f}",
                'X-Fy': f"{float(intr.get('fy') or 0.0):.4f}",
                'X-Cx': f"{float(intr.get('cx') or 0.0):.4f}",
                'X-Cy': f"{float(intr.get('cy') or 0.0):.4f}",
                'X-Intr-W': int(intr.get('width') or w),
                'X-Intr-H': int(intr.get('height') or h),
            })
        if path.startswith('/datasets/') and path.endswith('.zip'):
            if ('http://' + self.headers.get('Host', '') != s.origin
                    or self.headers.get('X-Session') != s.secret):
                return self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
            sid = unquote(path[len('/datasets/'):-4])
            try:
                fname, payload = s.recorder.build_session_zip(sid)
            except RecorderError:
                return self.send(404, {})
            ascii_fname = fname.encode('ascii', 'replace').decode('ascii').replace('?', '_')
            return self.send_raw(200, payload, 'application/zip', {
                'Content-Disposition': f'attachment; filename="{ascii_fname}"; filename*=UTF-8\'\'{quote(fname)}',
            })
        if path.startswith('/meshes/'):
            if '\\' in path or '\x00' in path or '..' in path:
                return self.send(404, {})
            meshes_root = (WEB / 'meshes').resolve()
            target = (WEB / path.lstrip('/')).resolve()
            if not target.is_relative_to(meshes_root) or target.suffix != '.bin' or not target.is_file():
                return self.send(404, {})
            return self.send_raw(200, target.read_bytes(), 'application/octet-stream')
        name = 'index.html' if path == '/' else path[1:]
        file = WEB / name
        if name != file.name or file.suffix not in MIME or not file.is_file():
            return self.send(404, {})
        self.send(200, file.read_bytes(), MIME[file.suffix])

    def do_POST(self):
        s = self.server
        if (self.path != '/api' or self.headers.get('Origin') != s.origin
                or 'http://' + self.headers.get('Host', '') != s.origin
                or self.headers.get('X-Session') != s.secret):
            return self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
        try:
            n = int(self.headers.get('Content-Length', 0))
            if not 0 < n <= 16384:
                return self.send(400, {'error': '请求长度无效。'})
            data = json.loads(self.rfile.read(n))
            result = s.dispatch(data)
        except Refused as e:
            return self.send(409, {'error': str(e)})
        except Exception as e:
            traceback.print_exc()
            return self.send(500, {'error': '操作未确认，请检查设备和驱动。' + str(e)[:160]})
        self.send(200, result)


def _print_help():
    print('------------------------------------------------------------')
    print('终端安全控制命令（输入命令后按回车）：')
    print('  q / stop   安全停机（关相机 → 防刮擦归零 → 软着陆 → 失能 → 断开退出）')
    print('  d / direct 直接断开并退出（关相机 + 关闭 CAN，不移动机械臂）')
    print('  e / estop  立即触发电子急停并关闭相机（保持服务运行，便于排查）')
    print('  s / status 查看当前机械臂与相机状态')
    print('  h / help   显示本帮助')
    print('  Ctrl+C     第1次：安全停机；停机途中第2次：立即电子急停强退')
    print('------------------------------------------------------------', flush=True)


def _print_status(server):
    with server.gate:
        c = server.controller
        try:
            st = c.refresh()
        except Exception as exc:
            print(f'[状态] 读取机械臂状态失败：{exc}', flush=True)
            return
    mode = '真机模式' if st['real'] else '模拟模式'
    q_txt = '—' if not st.get('q') else ', '.join(f'{v:.1f}°' for v in st['q'])
    mz = f"{st['min_z_mm']:.0f} mm" if st.get('min_z_mm') is not None else '—'
    cam = server.depth.status(scan=False)
    cam_txt = (f"运行中 ({cam['fps']} fps, IR={'开' if cam.get('ir_active') else '关'})"
               if cam.get('running') else '未开启')
    print(f"[状态] {mode} · {st.get('model_name')} · 固件 {st.get('fw') or '—'} · "
          f"使能 {st.get('enabled')}/{st.get('dof')} · 离地 {mz}", flush=True)
    print(f'[状态] 关节角度：[{q_txt}] · 故障：{st.get("fault") or "无"}', flush=True)
    print(f'[状态] Dabai 相机：{cam_txt} · Web：{server.origin}/#{server.secret}', flush=True)


def _start_console_loop(server):
    def worker():
        while not server._shutdown_evt.is_set() and not server.shutting_down:
            try:
                line = sys.stdin.readline()
            except Exception:
                break
            if not line:
                break
            cmd = line.strip().lower()
            if not cmd:
                continue
            if cmd in ('q', 'quit', 'exit', 'stop'):
                print('[命令] 收到安全停机请求…', flush=True)
                server.request_shutdown('safe')
                break
            if cmd in ('d', 'direct'):
                print('[命令] 收到直接断开退出请求（不移动机械臂）…', flush=True)
                server.request_shutdown('direct')
                break
            if cmd in ('e', 'estop', '!'):
                try:
                    server.depth.stop()
                except Exception:
                    pass
                with server.gate:
                    try:
                        server.controller.command('stop', {})
                    except Exception as exc:
                        print(f'[电子急停] 发送异常：{exc}（请立即使用硬件急停！）', flush=True)
                print('[电子急停] 已发送急停指令、锁定控制器并关闭相机！如需退出请输入 d 回车。', flush=True)
            elif cmd in ('s', 'status'):
                _print_status(server)
            elif cmd in ('h', 'help', '?'):
                _print_help()
            else:
                print(f'未知命令：{cmd!r}（输入 h 查看帮助，q 安全停机退出）', flush=True)

    t = threading.Thread(target=worker, name='console-ctl', daemon=True)
    t.start()
    return t


def main():
    with Station() as server:
        address = server.origin + '/#' + server.secret
        print('PiPER X  |  请保留本窗口。输入 q 回车可安全停机并退出（详见下方命令）。')
        print(address, flush=True)
        headless = '--headless' in sys.argv
        if not headless:
            _print_help()
            try:
                if os.name == 'nt':
                    os.startfile(address)
                else:
                    webbrowser.open(address)
            except OSError:
                print('请复制上面的完整地址至 Edge 或 Chrome。')
            if sys.stdin and sys.stdin.isatty():
                _start_console_loop(server)

        def on_sigint(signum, frame):
            if server.shutting_down or server._shutdown_evt.is_set():
                print('\n[警告] 收到二次 Ctrl+C，立即触发电子急停并中止！', flush=True)
                server.request_shutdown('safe')
            else:
                print('\n[提示] 收到 Ctrl+C，正在执行安全停机（再次按 Ctrl+C 立即急停强退）…', flush=True)
                server.request_shutdown('safe')

        def on_sigterm(signum, frame):
            print('\n[提示] 收到系统终止信号，直接释放相机与 CAN 通信…', flush=True)
            server.request_shutdown('direct')

        try:
            signal.signal(signal.SIGINT, on_sigint)
            signal.signal(signal.SIGTERM, on_sigterm)
            if hasattr(signal, 'SIGBREAK'):
                signal.signal(signal.SIGBREAK, on_sigterm)
        except (ValueError, OSError):
            pass

        server.timeout = .25
        try:
            while (not server._shutdown_evt.is_set()
                   and (time.monotonic() - server.last_visit < 120
                        or server.controller.hw
                        or server.depth.status()['running'])):
                server.handle_request()
        except KeyboardInterrupt:
            server.request_shutdown('safe')
        finally:
            park = (server._shutdown_mode != 'direct')
            server.safe_shutdown(park=park, tick_http=True)


if __name__ == '__main__':
    main()
