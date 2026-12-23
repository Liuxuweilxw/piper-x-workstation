"""Pure-stdlib synchronized dataset recorder & lossless PNG/PLY encoders for PiPER X + DaBai."""
from __future__ import annotations

from array import array
import datetime
import io
import json
import math
from pathlib import Path
import re
import shutil
import struct
import sys
import threading
import time
from typing import Any, Sequence
import zipfile
import zlib

from core.config import DEFAULT_DATASETS_DIR, atomic_write_json
from core.errors import RecorderError
from core.kinematics import fk_pose_mm_deg, fk_tcp_pose_mm_deg, fk_transform, mat4_mul
from core.logging_setup import get_logger
from core.safety import fk_min_z
from services.hand_eye import flange_to_cam_matrix, load_hand_eye

logger = get_logger('services.recorder')

_SESSION_RE = re.compile(r'^[A-Za-z0-9_\-\u4e00-\u9fff]{1,64}$')
_SLUG_RE = re.compile(r'[^A-Za-z0-9_\-\u4e00-\u9fff]+')


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    body = tag + data
    return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body) & 0xFFFFFFFF)


def encode_gray_png(
    raw_bytes: bytes | bytearray,
    width: int,
    height: int,
    bit_depth: int = 16,
    scale: float = 1.0,
) -> bytes:
    """Encode raw grayscale buffer (uint16 LE or uint8) to lossless PNG bytes."""
    if width <= 0 or height <= 0:
        raise ValueError('Invalid PNG dimensions')
    n = width * height
    if bit_depth == 16:
        if len(raw_bytes) < n * 2:
            raise ValueError(f'16-bit buffer too small: {len(raw_bytes)} < {n * 2}')
        arr = array('H')
        arr.frombytes(raw_bytes[: n * 2])
        if sys.byteorder == 'big':
            arr.byteswap()
        sc = float(scale) if (scale and math.isfinite(scale) and scale > 0) else 1.0
        if abs(sc - 1.0) > 1e-4:
            for i in range(n):
                v = arr[i]
                if v:
                    mm = int(round(v * sc))
                    arr[i] = 65535 if mm > 65535 else (0 if mm < 0 else mm)
        if sys.byteorder == 'little':
            arr.byteswap()
        data = arr.tobytes()
        row_bytes = width * 2
    elif bit_depth == 8:
        if len(raw_bytes) < n:
            raise ValueError(f'8-bit buffer too small: {len(raw_bytes)} < {n}')
        data = bytes(raw_bytes[:n])
        row_bytes = width
    else:
        raise ValueError(f'Unsupported bit depth: {bit_depth}')

    raw_rows = bytearray((row_bytes + 1) * height)
    dst_stride = row_bytes + 1
    for y in range(height):
        src_off = y * row_bytes
        dst_off = y * dst_stride
        raw_rows[dst_off] = 0
        raw_rows[dst_off + 1 : dst_off + dst_stride] = data[src_off : src_off + row_bytes]

    ihdr = struct.pack('>IIBBBBB', width, height, bit_depth, 0, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=1)
    return b'\x89PNG\r\n\x1a\n' + _png_chunk(b'IHDR', ihdr) + _png_chunk(b'IDAT', idat) + _png_chunk(b'IEND', b'')


def encode_depth_ply(
    depth_bytes: bytes | bytearray,
    width: int,
    height: int,
    scale: float,
    intr: dict[str, Any] | None,
    q_deg: Sequence[float] | None = None,
    hand_eye_cfg: dict[str, Any] | None = None,
    stride: int = 2,
    max_mm: float = 2500.0,
) -> bytes:
    """Export depth buffer to ASCII PLY point cloud (meters) in base or camera optical frame."""
    if not depth_bytes or width <= 0 or height <= 0 or len(depth_bytes) < width * height * 2:
        raise ValueError('无效的深度帧数据')
    intr = intr or {}
    fx = float(intr.get('fx') or 0.0)
    fy = float(intr.get('fy') or 0.0)
    cx = float(intr.get('cx') or 0.0)
    cy = float(intr.get('cy') or 0.0)
    iw = int(intr.get('width') or 0)
    ih = int(intr.get('height') or 0)
    if fx <= 0 or fy <= 0:
        raise ValueError('缺少有效的相机内参，无法生成点云')
    if iw > 0 and ih > 0 and (iw != width or ih != height):
        sx = width / float(iw)
        sy = height / float(ih)
        fx *= sx
        cx *= sx
        fy *= sy
        cy *= sy

    sc = float(scale) if (scale and math.isfinite(scale) and scale > 0) else 1.0
    st = max(1, int(stride))
    use_base = bool(q_deg and len(q_deg) >= 6 and hand_eye_cfg)
    t_bc = None
    if use_base:
        assert q_deg is not None
        t_bc = mat4_mul(fk_transform(q_deg[:6]), flange_to_cam_matrix(hand_eye_cfg))
        r00, r01, r02, tx = t_bc[0]
        r10, r11, r12, ty = t_bc[1]
        r20, r21, r22, tz = t_bc[2]
    inv_fx = 1.0 / fx
    inv_fy = 1.0 / fy
    lines: list[str] = []
    for v in range(0, height, st):
        row_off = v * width * 2
        y_factor = (v - cy) * inv_fy
        for u in range(0, width, st):
            rv = struct.unpack_from('<H', depth_bytes, row_off + u * 2)[0]
            if not rv:
                continue
            z_mm = rv * sc
            if z_mm < 50.0 or z_mm > max_mm:
                continue
            x_m = (u - cx) * inv_fx * z_mm * 0.001
            y_m = y_factor * z_mm * 0.001
            z_m = z_mm * 0.001
            if t_bc is not None:
                bx = r00 * x_m + r01 * y_m + r02 * z_m + tx
                by = r10 * x_m + r11 * y_m + r12 * z_m + ty
                bz = r20 * x_m + r21 * y_m + r22 * z_m + tz
                lines.append(f'{bx:.4f} {by:.4f} {bz:.4f}')
            else:
                lines.append(f'{x_m:.4f} {y_m:.4f} {z_m:.4f}')

    header = (
        'ply\n'
        'format ascii 1.0\n'
        f'element vertex {len(lines)}\n'
        'property float x\n'
        'property float y\n'
        'property float z\n'
        'end_header\n'
    )
    return (header + '\n'.join(lines) + ('\n' if lines else '')).encode('utf-8')


def _slugify(task: str) -> str:
    return _SLUG_RE.sub('_', (task or '').strip()).strip('_')[:20]


def _folder_size_kb(folder: Path) -> float:
    total = 0
    for f in folder.rglob('*'):
        if f.is_file():
            try:
                total += f.stat().st_size
            except OSError:
                pass
    return round(total / 1024.0, 1)


class DatasetRecorder:
    """Thread-safe synchronized RGB-D/IR + PiPER X kinematics snapshot and episode recorder."""

    def __init__(self, root_dir: Path | str | None = None) -> None:
        self.root_dir = Path(root_dir) if root_dir is not None else DEFAULT_DATASETS_DIR
        self._lock = threading.RLock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._recording = False
        self._session_id = ''
        self._session_dir: Path | None = None
        self._snap_session_id = ''
        self._snap_idx = 0
        self._task = ''
        self._hz = 5.0
        self._save_images = True
        self._frame_count = 0
        self._t0 = 0.0
        self._meta: dict[str, Any] = {}

    def _safe_session_dir(self, session_id: str) -> tuple[str, Path]:
        sid = (session_id or '').strip()
        if not _SESSION_RE.match(sid) or '..' in sid or '/' in sid or '\\' in sid:
            raise RecorderError('数据集会话 ID 无效。')
        root = self.root_dir.resolve()
        target = (self.root_dir / sid).resolve()
        if not target.is_relative_to(root):
            raise RecorderError('非法数据集路径。')
        return sid, target

    def _grab_frame(
        self,
        controller: Any,
        depth_cam: Any,
        gate: threading.RLock | threading.Lock | None = None,
    ) -> dict[str, Any]:
        if gate is not None:
            with gate:
                snap_c = (
                    controller.read_live_snapshot()
                    if hasattr(controller, 'read_live_snapshot')
                    else dict(controller.data or {}, real=bool(controller.hw), model=controller.model)
                )
        elif hasattr(controller, 'read_live_snapshot'):
            snap_c = controller.read_live_snapshot()
        else:
            d_raw = dict(controller.data or {})
            snap_c = dict(d_raw, real=bool(controller.hw), model=controller.model)

        q = list(snap_c['q']) if snap_c.get('q') else None
        flange = snap_c.get('flange_pose')
        tcp = None
        min_z = None
        if q and len(q) >= 6:
            try:
                min_z = round(fk_min_z(q[:6]), 1)
                if flange is None:
                    flange = fk_pose_mm_deg(q[:6])
                tcp = fk_tcp_pose_mm_deg(q[:6])
            except Exception as exc:
                logger.debug('Recorder FK snapshot skipped: %s', exc)
        c_frame = depth_cam.get_color()
        d_frame = depth_cam.get_depth()
        ir_frame = depth_cam.get_ir()
        cam_st = depth_cam.status(scan=False)
        return {
            'ts_wall': time.time(),
            'real': bool(snap_c.get('real')),
            'model': snap_c.get('model'),
            'fw': snap_c.get('fw') or '',
            'q_deg': [round(float(v), 3) for v in q] if q else None,
            'width_mm': round(float(snap_c['width']), 2) if snap_c.get('width') is not None else None,
            'flange_pose': flange,
            'tcp_pose': tcp,
            'min_z_mm': min_z,
            'color': c_frame,
            'depth': d_frame,
            'ir': ir_frame,
            'cam_status': {
                'running': bool(cam_st.get('running')),
                'align': cam_st.get('align') or 'off',
                'aligned': bool(cam_st.get('aligned')),
                'intrinsics': cam_st.get('intrinsics') or {},
                'device': cam_st.get('device'),
            },
        }

    def _write_frame(
        self,
        session_dir: Path,
        idx: int,
        t0: float,
        snap: dict[str, Any],
        save_images: bool = True,
        save_ply: bool = False,
        hand_eye_cfg: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        files: dict[str, str] = {}
        if save_images and snap['color'] is not None:
            cbytes, cmime, _cw, _ch, cfid = snap['color']
            ext = 'jpg' if 'jpeg' in (cmime or '') else 'bmp'
            rel = f'rgb/{idx:06d}.{ext}'
            p = session_dir / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(cbytes)
            files['rgb'] = rel
        else:
            cfid = None

        if save_images and snap['depth'] is not None:
            dbytes, dw, dh, scale, aligned, intr, dfid = snap['depth']
            rel = f'depth/{idx:06d}.png'
            p = session_dir / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(encode_gray_png(dbytes, dw, dh, bit_depth=16, scale=scale))
            files['depth'] = rel
            if save_ply and intr and float(intr.get('fx') or 0) > 0:
                ply_rel = f'ply/{idx:06d}.ply'
                pp = session_dir / ply_rel
                pp.parent.mkdir(parents=True, exist_ok=True)
                pp.write_bytes(
                    encode_depth_ply(
                        dbytes,
                        dw,
                        dh,
                        scale,
                        intr,
                        q_deg=snap['q_deg'],
                        hand_eye_cfg=hand_eye_cfg,
                        stride=2,
                    )
                )
                files['ply'] = ply_rel
        else:
            dfid = None
            aligned = False

        if save_images and snap['ir'] is not None:
            ibytes, iw, ih, _bits, _fmt, ifid = snap['ir']
            rel = f'ir/{idx:06d}.png'
            p = session_dir / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            bit_depth = 16 if len(ibytes) >= iw * ih * 2 else 8
            p.write_bytes(encode_gray_png(ibytes, iw, ih, bit_depth=bit_depth, scale=1.0))
            files['ir'] = rel
        else:
            ifid = None

        rec = {
            'idx': idx,
            't_s': round(time.monotonic() - t0, 4),
            'ts': round(snap['ts_wall'], 3),
            'real': snap['real'],
            'q_deg': snap['q_deg'],
            'width_mm': snap['width_mm'],
            'flange_pose': snap['flange_pose'],
            'tcp_pose': snap['tcp_pose'],
            'min_z_mm': snap['min_z_mm'],
            'frame_ids': {'color': cfid, 'depth': dfid, 'ir': ifid},
            'depth_unit': 'mm_uint16',
            'aligned': aligned,
            'files': files,
        }
        with (session_dir / 'frames.jsonl').open('a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        return rec

    def capture_snapshot(
        self,
        controller: Any,
        depth_cam: Any,
        task: str = '',
        save_ply: bool = False,
        gate: threading.RLock | threading.Lock | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            self.root_dir.mkdir(parents=True, exist_ok=True)
            slug = _slugify(task)
            he_cfg = load_hand_eye()
            snap = self._grab_frame(controller, depth_cam, gate=gate)
            if not self._snap_session_id or not (self.root_dir / self._snap_session_id).is_dir():
                ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
                sid = f'snap_{ts}' + (f'_{slug}' if slug else '')
                sdir = self.root_dir / sid
                sdir.mkdir(parents=True, exist_ok=True)
                self._snap_session_id = sid
                self._snap_idx = 0
                meta = {
                    'id': sid,
                    'kind': 'snapshot',
                    'task': task or '同步单帧快照',
                    'created_at': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                    'model': snap['model'],
                    'fw': snap['fw'],
                    'depth_unit': 'mm_uint16',
                    'camera': snap['cam_status'],
                    'hand_eye': he_cfg,
                    'frame_count': 0,
                }
                atomic_write_json(sdir / 'meta.json', meta)
            else:
                sid = self._snap_session_id
                sdir = self.root_dir / sid
                meta = json.loads((sdir / 'meta.json').read_text(encoding='utf-8'))

            idx = self._snap_idx
            self._snap_idx += 1
            rec = self._write_frame(
                sdir,
                idx,
                time.monotonic(),
                snap,
                save_images=True,
                save_ply=save_ply,
                hand_eye_cfg=he_cfg,
            )
            meta['frame_count'] = self._snap_idx
            meta['updated_at'] = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
            atomic_write_json(sdir / 'meta.json', meta)
            return {
                'ok': True,
                'session_id': sid,
                'frame_idx': idx,
                'files': rec['files'],
                'status': self.status(include_sessions=True),
            }

    def start_episode(
        self,
        controller: Any,
        depth_cam: Any,
        task: str = '',
        hz: float = 5.0,
        save_images: bool = True,
        max_frames: int = 3600,
        gate: threading.RLock | threading.Lock | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if self._recording:
                raise RecorderError('当前已有轨迹录包正在进行中，请先停止录包。')
            self.root_dir.mkdir(parents=True, exist_ok=True)
            freq = max(1.0, min(15.0, float(hz)))
            slug = _slugify(task)
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            sid = f'ep_{ts}' + (f'_{slug}' if slug else '')
            sdir = self.root_dir / sid
            sdir.mkdir(parents=True, exist_ok=True)
            he_cfg = load_hand_eye()
            snap0 = self._grab_frame(controller, depth_cam, gate=gate)
            meta = {
                'id': sid,
                'kind': 'episode',
                'task': task or '连续示教轨迹',
                'hz': freq,
                'save_images': bool(save_images),
                'created_at': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
                'model': snap0['model'],
                'fw': snap0['fw'],
                'depth_unit': 'mm_uint16',
                'camera': snap0['cam_status'],
                'hand_eye': he_cfg,
                'frame_count': 0,
            }
            atomic_write_json(sdir / 'meta.json', meta)
            self._recording = True
            self._session_id = sid
            self._session_dir = sdir
            self._task = meta['task']
            self._hz = freq
            self._save_images = bool(save_images)
            self._frame_count = 0
            self._t0 = time.monotonic()
            self._meta = meta
            self._stop_evt.clear()

            period = 1.0 / freq

            def loop() -> None:
                next_t = time.monotonic()
                while not self._stop_evt.is_set() and self._frame_count < max_frames:
                    try:
                        snap = self._grab_frame(controller, depth_cam, gate=gate)
                        self._write_frame(
                            sdir,
                            self._frame_count,
                            self._t0,
                            snap,
                            save_images=self._save_images,
                            save_ply=False,
                            hand_eye_cfg=he_cfg,
                        )
                        self._frame_count += 1
                    except Exception as exc:
                        logger.warning('Episode frame write skipped: %s', exc)
                    next_t += period
                    wait = next_t - time.monotonic()
                    if wait > 0:
                        self._stop_evt.wait(wait)
                    else:
                        next_t = time.monotonic()
                self._finalize_episode()

            t = threading.Thread(target=loop, name='dataset-recorder', daemon=True)
            self._thread = t
            t.start()
            return self.status(include_sessions=True)

    def _finalize_episode(self) -> None:
        with self._lock:
            if not self._session_dir:
                self._recording = False
                return
            meta = dict(self._meta)
            meta['frame_count'] = self._frame_count
            meta['duration_s'] = round(max(0.0, time.monotonic() - self._t0), 2)
            meta['ended_at'] = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
            try:
                atomic_write_json(self._session_dir / 'meta.json', meta)
            except OSError as exc:
                logger.warning('Failed to persist finalized episode meta: %s', exc)
            self._recording = False
            self._meta = meta

    def stop_episode(self) -> dict[str, Any]:
        t = None
        with self._lock:
            if not self._recording and self._thread is None:
                return self.status(include_sessions=True)
            self._stop_evt.set()
            t = self._thread
            self._thread = None
        if t and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=3.0)
        self._finalize_episode()
        return self.status(include_sessions=True)

    def list_sessions(self) -> list[dict[str, Any]]:
        if not self.root_dir.is_dir():
            return []
        items: list[dict[str, Any]] = []
        for entry in sorted(self.root_dir.iterdir(), key=lambda p: p.name, reverse=True):
            if not entry.is_dir():
                continue
            mp = entry / 'meta.json'
            if not mp.is_file():
                continue
            try:
                meta = json.loads(mp.read_text(encoding='utf-8'))
            except Exception:
                continue
            items.append({
                'id': entry.name,
                'kind': meta.get('kind') or 'episode',
                'task': meta.get('task') or '',
                'created_at': meta.get('created_at') or '',
                'frame_count': int(meta.get('frame_count') or 0),
                'duration_s': meta.get('duration_s'),
                'size_kb': _folder_size_kb(entry),
                'has_rgb': (entry / 'rgb').is_dir(),
                'has_depth': (entry / 'depth').is_dir(),
                'has_ir': (entry / 'ir').is_dir(),
                'has_ply': (entry / 'ply').is_dir(),
                'active': self._recording and self._session_id == entry.name,
            })
        return items

    def status(self, include_sessions: bool = True) -> dict[str, Any]:
        with self._lock:
            elapsed = round(max(0.0, time.monotonic() - self._t0), 1) if self._recording else 0.0
            out: dict[str, Any] = {
                'recording': self._recording,
                'session_id': self._session_id if self._recording else '',
                'task': self._task if self._recording else '',
                'hz': self._hz,
                'frame_count': self._frame_count if self._recording else 0,
                'elapsed_s': elapsed,
                'root_dir': str(self.root_dir),
            }
            if include_sessions:
                out['sessions'] = self.list_sessions()
            return out

    def write_session_zip_to(self, session_id: str, fileobj: Any) -> str:
        """Stream a session directory into ``fileobj`` as a ZIP archive without double-compressing images."""
        sid, target = self._safe_session_dir(session_id)
        if not target.is_dir():
            raise RecorderError('未找到该数据集会话。')
        stored_exts = {'.jpg', '.jpeg', '.png'}
        with zipfile.ZipFile(fileobj, 'w', allowZip64=True) as zf:
            for file in sorted(target.rglob('*')):
                if file.is_file():
                    arc = f'{sid}/{file.relative_to(target).as_posix()}'
                    comp = zipfile.ZIP_STORED if file.suffix.lower() in stored_exts else zipfile.ZIP_DEFLATED
                    zf.write(file, arc, compress_type=comp)
        return f'{sid}.zip'

    def build_session_zip(self, session_id: str) -> tuple[str, bytes]:
        buf = io.BytesIO()
        fname = self.write_session_zip_to(session_id, buf)
        return fname, buf.getvalue()

    def delete_session(self, session_id: str) -> dict[str, Any]:
        with self._lock:
            sid, target = self._safe_session_dir(session_id)
            if self._recording and sid == self._session_id:
                raise RecorderError('不可删除正在录制中的数据会话，请先停止录包。')
            if not target.is_dir():
                raise RecorderError('未找到该数据集会话。')
            if sid == self._snap_session_id:
                self._snap_session_id = ''
                self._snap_idx = 0
            shutil.rmtree(target)
            return self.status(include_sessions=True)


__all__ = ['DEFAULT_DATASETS_DIR', 'RecorderError', 'encode_gray_png', 'encode_depth_ply', 'DatasetRecorder']
