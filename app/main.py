"""Local-only Windows workstation entrypoint. No camera frames or commands leave the PC."""
from __future__ import annotations

import os
import signal
import sys
import time
import webbrowser

from core.config import IDLE_SHUTDOWN_S
from core.logging_setup import configure_logging
from server.console import print_help, start_console_loop
from server.http_handler import Handler
from server.station import Station


def _install_signal_handlers(server: Station) -> None:
    def on_sigint(_signum: int, _frame: object) -> None:
        if server.shutting_down or server._shutdown_evt.is_set():
            print('\n[警告] 收到二次 Ctrl+C，立即触发电子急停并中止！', flush=True)
            server.request_shutdown('safe')
        else:
            print('\n[提示] 收到 Ctrl+C，正在执行安全停机（再次按 Ctrl+C 立即急停强退）…', flush=True)
            server.request_shutdown('safe')

    def on_sigterm(_signum: int, _frame: object) -> None:
        print('\n[提示] 收到系统终止信号，直接释放相机与 CAN 通信…', flush=True)
        server.request_shutdown('direct')

    try:
        signal.signal(signal.SIGINT, on_sigint)
        signal.signal(signal.SIGTERM, on_sigterm)
        if hasattr(signal, 'SIGBREAK'):
            signal.signal(signal.SIGBREAK, on_sigterm)
    except (ValueError, OSError):
        pass


def main() -> None:
    configure_logging()
    with Station() as server:
        address = f'{server.origin}/#{server.secret}'
        print('PiPER X  |  请保留本窗口。输入 q 回车可安全停机并退出（详见下方命令）。')
        print(address, flush=True)
        headless = '--headless' in sys.argv
        if not headless:
            print_help()
            try:
                if os.name == 'nt':
                    os.startfile(address)
                else:
                    webbrowser.open(address)
            except OSError:
                print('请复制上面的完整地址至 Edge 或 Chrome。')
            if sys.stdin and sys.stdin.isatty():
                start_console_loop(server)

        _install_signal_handlers(server)
        server.timeout = 0.25
        try:
            while (
                not server._shutdown_evt.is_set()
                and (
                    time.monotonic() - server.last_visit < IDLE_SHUTDOWN_S
                    or server.controller.hw
                    or server.depth.status()['running']
                )
            ):
                server.handle_request()
        except KeyboardInterrupt:
            server.request_shutdown('safe')
        finally:
            park = server._shutdown_mode != 'direct'
            server.safe_shutdown(park=park, tick_http=True)


__all__ = ['Station', 'Handler', 'main']

if __name__ == '__main__':
    main()
