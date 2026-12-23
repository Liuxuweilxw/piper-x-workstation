"""Interactive terminal control loop for safe shutdown, E-stop, and live status."""
from __future__ import annotations

import sys
import threading
from typing import Any


def print_help() -> None:
    print('------------------------------------------------------------')
    print('终端安全控制命令（输入命令后按回车）：')
    print('  q / stop   安全停机（关相机 → 防刮擦归零 → 软着陆 → 失能 → 断开退出）')
    print('  d / direct 直接断开并退出（关相机 + 关闭 CAN，不移动机械臂）')
    print('  e / estop  立即触发电子急停并关闭相机（保持服务运行，便于排查）')
    print('  s / status 查看当前机械臂与相机状态')
    print('  h / help   显示本帮助')
    print('  Ctrl+C     第1次：安全停机；停机途中第2次：立即电子急停强退')
    print('------------------------------------------------------------', flush=True)


def print_status(server: Any) -> None:
    with server.gate:
        try:
            st = server.controller.refresh()
        except Exception as exc:
            print(f'[状态] 读取机械臂状态失败：{exc}', flush=True)
            return
    mode = '真机模式' if st['real'] else '模拟模式'
    q_txt = '—' if not st.get('q') else ', '.join(f'{v:.1f}°' for v in st['q'])
    mz = f"{st['min_z_mm']:.0f} mm" if st.get('min_z_mm') is not None else '—'
    cam = server.depth.status(scan=False)
    cam_txt = (
        f"运行中 ({cam['fps']} fps, IR={'开' if cam.get('ir_active') else '关'})"
        if cam.get('running')
        else '未开启'
    )
    print(
        f"[状态] {mode} · {st.get('model_name')} · 固件 {st.get('fw') or '—'} · "
        f"使能 {st.get('enabled')}/{st.get('dof')} · 离地 {mz}",
        flush=True,
    )
    print(f'[状态] 关节角度：[{q_txt}] · 故障：{st.get("fault") or "无"}', flush=True)
    print(f'[状态] Dabai 相机：{cam_txt} · Web：{server.origin}/#{server.secret}', flush=True)


def start_console_loop(server: Any) -> threading.Thread:
    """Spawn a daemon thread listening to stdin for terminal safety commands."""

    def worker() -> None:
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
                print_status(server)
            elif cmd in ('h', 'help', '?'):
                print_help()
            else:
                print(f'未知命令：{cmd!r}（输入 h 查看帮助，q 安全停机退出）', flush=True)

    t = threading.Thread(target=worker, name='console-ctl', daemon=True)
    t.start()
    return t


__all__ = ['print_help', 'print_status', 'start_console_loop']
