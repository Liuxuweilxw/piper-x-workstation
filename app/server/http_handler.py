"""Hardened local-only HTTP request handler for static assets, depth streams, and JSON RPC."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler
import json
from pathlib import Path
import shutil
import tempfile
import time
from typing import Any
from urllib.parse import parse_qs, quote, unquote

from core.config import MAX_API_BODY_BYTES, WEB_DIR
from core.errors import RecorderError, Refused
from core.logging_setup import get_logger

logger = get_logger('server.http')

MIME: dict[str, str] = {
    '.html': 'text/html',
    '.js': 'text/javascript',
    '.css': 'text/css',
    '.svg': 'image/svg+xml',
}
CSP_POLICY = (
    "default-src 'self'; "
    "frame-ancestors 'none'; "
    "style-src 'self' 'unsafe-inline'; "
    "img-src 'self' data: blob:; "
    "object-src 'none'; "
    "base-uri 'none'"
)


def _has_unsafe_path_chars(path: str) -> bool:
    return '\\' in path or '\x00' in path or '..' in path


def _resolve_under(root: Path, rel_path: str) -> Path | None:
    if _has_unsafe_path_chars(rel_path):
        return None
    root_res = root.resolve()
    target = (root_res / rel_path.lstrip('/')).resolve()
    if not target.is_relative_to(root_res) or not target.is_file():
        return None
    return target


class Handler(BaseHTTPRequestHandler):
    """Strict loopback HTTP handler with session-secret, Host/Origin, CSP, and traversal guards."""

    server: Any

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _valid_session(self, require_origin: bool = False) -> bool:
        s = self.server
        if 'http://' + self.headers.get('Host', '') != s.origin:
            return False
        if self.headers.get('X-Session') != s.secret:
            return False
        if require_origin and self.headers.get('Origin') != s.origin:
            return False
        return True

    def send(self, code: int, content: bytes | Any, mime: str = 'application/json') -> None:
        payload = content if isinstance(content, bytes) else json.dumps(content, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', CSP_POLICY)
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def send_raw(
        self,
        code: int,
        content: bytes,
        mime: str,
        extra_headers: dict[str, Any] | None = None,
    ) -> None:
        self.send_response(code)
        if code != 204:
            self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Referrer-Policy', 'no-referrer')
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, str(v))
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        if content:
            self.wfile.write(content)

    def _serve_depth_stream(self, path: str, since_fid: int | None = None) -> None:
        s = self.server
        if not self._valid_session():
            self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
            return
        # Updating a float attribute is atomic under CPython; avoid contending with Station.gate.
        s.last_visit = time.monotonic()
        if path == '/depth/color':
            item = s.depth.get_color()
            if not item or (since_fid is not None and item[4] == since_fid):
                self.send_raw(204, b'', 'application/octet-stream')
                return
            data, mime, w, h, fid = item
            self.send_raw(200, data, mime, {'X-Frame-Id': fid, 'X-Width': w, 'X-Height': h})
            return
        if path == '/depth/ir':
            item = s.depth.get_ir()
            if not item or (since_fid is not None and item[5] == since_fid):
                self.send_raw(204, b'', 'application/octet-stream')
                return
            data, w, h, bits, fmt, fid = item
            self.send_raw(
                200,
                data,
                'application/octet-stream',
                {'X-Frame-Id': fid, 'X-Width': w, 'X-Height': h, 'X-Bit-Depth': bits, 'X-Format': fmt},
            )
            return
        item = s.depth.get_depth()
        if not item or (since_fid is not None and item[6] == since_fid):
            self.send_raw(204, b'', 'application/octet-stream')
            return
        data, w, h, scale, aligned, intr, fid = item
        intr = intr or {}
        self.send_raw(
            200,
            data,
            'application/octet-stream',
            {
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
            },
        )

    def _serve_dataset_zip(self, path: str) -> None:
        if not self._valid_session():
            self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
            return
        sid = unquote(path[len('/datasets/') : -4])
        with tempfile.TemporaryFile() as tmp:
            try:
                fname = self.server.recorder.write_session_zip_to(sid, tmp)
            except RecorderError:
                self.send(404, {})
                return
            size = tmp.tell()
            tmp.seek(0)
            ascii_fname = fname.encode('ascii', 'replace').decode('ascii').replace('?', '_')
            self.send_response(200)
            self.send_header('Content-Type', 'application/zip')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Referrer-Policy', 'no-referrer')
            self.send_header(
                'Content-Disposition',
                f'attachment; filename="{ascii_fname}"; filename*=UTF-8\'\'{quote(fname)}',
            )
            self.send_header('Content-Length', str(size))
            self.end_headers()
            shutil.copyfileobj(tmp, self.wfile, length=65536)

    def _serve_static(self, path: str) -> None:
        if path.startswith('/meshes/'):
            target = _resolve_under(WEB_DIR / 'meshes', path[len('/meshes/') :])
            if not target or target.suffix != '.bin':
                self.send(404, {})
                return
            self.send_raw(200, target.read_bytes(), 'application/octet-stream')
            return
        if path.startswith('/js/'):
            target = _resolve_under(WEB_DIR / 'js', path[len('/js/') :])
            if not target or target.suffix != '.js':
                self.send(404, {})
                return
            self.send(200, target.read_bytes(), MIME['.js'])
            return
        name = 'index.html' if path == '/' else path[1:]
        file = WEB_DIR / name
        if name != file.name or file.suffix not in MIME or not file.is_file():
            self.send(404, {})
            return
        self.send(200, file.read_bytes(), MIME[file.suffix])

    def do_GET(self) -> None:
        path, _, query = self.path.partition('?')
        if path in ('/depth/color', '/depth/map', '/depth/ir'):
            since_fid: int | None = None
            if query:
                raw_since = parse_qs(query).get('since', [None])[0]
                if raw_since is not None:
                    try:
                        since_fid = int(raw_since)
                    except ValueError:
                        since_fid = None
            self._serve_depth_stream(path, since_fid=since_fid)
            return
        if path.startswith('/datasets/') and path.endswith('.zip'):
            self._serve_dataset_zip(path)
            return
        self._serve_static(path)

    def do_POST(self) -> None:
        if self.path != '/api' or not self._valid_session(require_origin=True):
            self.send(403, {'error': '无效会话。请用启动窗口里的地址打开。'})
            return
        try:
            n = int(self.headers.get('Content-Length', 0))
            if not 0 < n <= MAX_API_BODY_BYTES:
                self.send(400, {'error': '请求长度无效。'})
                return
            data = json.loads(self.rfile.read(n))
            if not isinstance(data, dict) or not isinstance(data.get('action'), str):
                self.send(400, {'error': '请求体需为包含 action 字段的 JSON 对象。'})
                return
            result = self.server.dispatch(data)
        except json.JSONDecodeError:
            self.send(400, {'error': '请求 JSON 格式无效。'})
            return
        except Refused as exc:
            self.send(409, {'error': str(exc)})
            return
        except Exception as exc:
            logger.exception('Unhandled API error')
            self.send(500, {'error': '操作未确认，请检查设备和驱动。' + str(exc)[:160]})
            return
        self.send(200, result)


__all__ = ['Handler', 'MIME', 'CSP_POLICY']
