"""OrbbecSDK v1 ctypes wrapper and RGB-D depth service (pure Python stdlib).

Supports legacy OpenNI-protocol Orbbec cameras such as Dabai / Dabai DC1
(VID 0x2BC5, PID 0x0557/0x0657) via runtime/orbbec/bin/x64/OrbbecSDK.dll.
"""
import ctypes
from ctypes import (
    POINTER,
    Structure,
    byref,
    c_bool,
    c_char_p,
    c_float,
    c_int,
    c_int16,
    c_uint8,
    c_uint32,
    c_void_p,
)
import math
import os
from pathlib import Path
import struct
import threading
import time

# Default DLL location inside the portable workstation runtime.
DEFAULT_SDK_DIR = Path(__file__).resolve().parents[1] / 'runtime' / 'orbbec' / 'bin' / 'x64'

# Constants from libobsensor/h/ObTypes.h
OB_SENSOR_IR = 1
OB_SENSOR_COLOR = 2
OB_SENSOR_DEPTH = 3
OB_SENSOR_ACCEL = 4
OB_SENSOR_GYRO = 5
OB_SENSOR_IR_LEFT = 6
OB_SENSOR_IR_RIGHT = 7

OB_SENSOR_NAMES = {
    OB_SENSOR_IR: 'IR',
    OB_SENSOR_COLOR: 'COLOR',
    OB_SENSOR_DEPTH: 'DEPTH',
    OB_SENSOR_ACCEL: 'ACCEL',
    OB_SENSOR_GYRO: 'GYRO',
    OB_SENSOR_IR_LEFT: 'IR_LEFT',
    OB_SENSOR_IR_RIGHT: 'IR_RIGHT',
}

OB_FORMAT_YUYV = 0
OB_FORMAT_YUY2 = 1
OB_FORMAT_UYVY = 2
OB_FORMAT_NV12 = 3
OB_FORMAT_NV21 = 4
OB_FORMAT_MJPG = 5
OB_FORMAT_Y16 = 8
OB_FORMAT_Y8 = 9
OB_FORMAT_Y10 = 10
OB_FORMAT_Y11 = 11
OB_FORMAT_Y12 = 12
OB_FORMAT_Y14 = 24
OB_FORMAT_I420 = 15
OB_FORMAT_RLE = 21
OB_FORMAT_RGB = 22
OB_FORMAT_BGR = 23
OB_FORMAT_RVL = 27
OB_FORMAT_Z16 = 28
OB_FORMAT_UNKNOWN = 0xFF

OB_FORMAT_NAMES = {
    OB_FORMAT_YUYV: 'YUYV',
    OB_FORMAT_YUY2: 'YUY2',
    OB_FORMAT_UYVY: 'UYVY',
    OB_FORMAT_NV12: 'NV12',
    OB_FORMAT_NV21: 'NV21',
    OB_FORMAT_MJPG: 'MJPG',
    OB_FORMAT_Y16: 'Y16',
    OB_FORMAT_Y8: 'Y8',
    OB_FORMAT_Y10: 'Y10',
    OB_FORMAT_Y11: 'Y11',
    OB_FORMAT_Y12: 'Y12',
    OB_FORMAT_Y14: 'Y14',
    OB_FORMAT_I420: 'I420',
    OB_FORMAT_RLE: 'RLE',
    OB_FORMAT_RGB: 'RGB',
    OB_FORMAT_BGR: 'BGR',
    OB_FORMAT_RVL: 'RVL',
    OB_FORMAT_Z16: 'Z16',
    OB_FORMAT_UNKNOWN: 'UNKNOWN',
}

OB_DEPTH_FORMATS = (
    OB_FORMAT_Y16, OB_FORMAT_Z16, OB_FORMAT_Y11,
    OB_FORMAT_Y12, OB_FORMAT_Y14, OB_FORMAT_RLE, OB_FORMAT_RVL,
)
OB_IR_FORMATS = (OB_FORMAT_Y10, OB_FORMAT_Y16, OB_FORMAT_Y8, OB_FORMAT_Y12, OB_FORMAT_Y14)

FORMAT_YUYV_TO_RGB = 0
FORMAT_I420_TO_RGB = 1
FORMAT_NV21_TO_RGB = 2
FORMAT_NV12_TO_RGB = 3
FORMAT_MJPG_TO_RGB = 7
FORMAT_UYVY_TO_RGB = 10
FORMAT_BGR_TO_RGB = 11

OB_CONVERT_TO_RGB = {
    OB_FORMAT_YUYV: FORMAT_YUYV_TO_RGB,
    OB_FORMAT_YUY2: FORMAT_YUYV_TO_RGB,
    OB_FORMAT_UYVY: FORMAT_UYVY_TO_RGB,
    OB_FORMAT_NV12: FORMAT_NV12_TO_RGB,
    OB_FORMAT_NV21: FORMAT_NV21_TO_RGB,
    OB_FORMAT_I420: FORMAT_I420_TO_RGB,
    OB_FORMAT_BGR: FORMAT_BGR_TO_RGB,
}

ALIGN_DISABLE = 0
ALIGN_D2C_HW_MODE = 1
ALIGN_D2C_SW_MODE = 2

ALIGN_MAP = {
    'off': ALIGN_DISABLE,
    'hw': ALIGN_D2C_HW_MODE,
    'sw': ALIGN_D2C_SW_MODE,
}

OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION = 2
OB_LOG_SEVERITY_ERROR = 3


class OBCameraIntrinsic(Structure):
    _pack_ = 1
    _fields_ = [
        ('fx', c_float),
        ('fy', c_float),
        ('cx', c_float),
        ('cy', c_float),
        ('width', c_int16),
        ('height', c_int16),
    ]


class OBCameraDistortion(Structure):
    _pack_ = 1
    _fields_ = [
        ('k1', c_float),
        ('k2', c_float),
        ('k3', c_float),
        ('k4', c_float),
        ('k5', c_float),
        ('k6', c_float),
        ('p1', c_float),
        ('p2', c_float),
    ]


class OBD2CTransform(Structure):
    _pack_ = 1
    _fields_ = [
        ('rot', c_float * 9),
        ('trans', c_float * 3),
    ]


class OBCameraParam(Structure):
    _pack_ = 1
    _fields_ = [
        ('depthIntrinsic', OBCameraIntrinsic),
        ('rgbIntrinsic', OBCameraIntrinsic),
        ('depthDistortion', OBCameraDistortion),
        ('rgbDistortion', OBCameraDistortion),
        ('transform', OBD2CTransform),
        ('isMirrored', c_bool),
    ]


class DepthError(Exception):
    pass


def _intrinsic_dict(intr):
    return {
        'fx': round(float(intr.fx), 4),
        'fy': round(float(intr.fy), 4),
        'cx': round(float(intr.cx), 4),
        'cy': round(float(intr.cy), 4),
        'width': int(intr.width),
        'height': int(intr.height),
    }


def _decode_cstr(ptr):
    if not ptr:
        return ''
    return ptr.decode('utf-8', errors='replace').strip()


def encode_rgb_bmp(rgb_bytes, width, height):
    """Encode packed RGB888 bytes into a standard 24-bit top-down BMP."""
    if width <= 0 or height <= 0:
        raise ValueError('Invalid BMP dimensions')
    expected = width * height * 3
    if len(rgb_bytes) < expected:
        raise ValueError(f'RGB buffer too small: {len(rgb_bytes)} < {expected}')
    row_src = width * 3
    pad = (4 - (row_src % 4)) % 4
    row_dst = row_src + pad
    img_size = row_dst * height
    file_size = 54 + img_size
    header = struct.pack(
        '<2sIHHI IiiHHIIIIII',
        b'BM', file_size, 0, 0, 54,
        40, width, -height, 1, 24, 0, img_size, 2835, 2835, 0, 0,
    )
    mv = memoryview(rgb_bytes)
    out = bytearray(file_size)
    out[:54] = header
    pos = 54
    for y in range(height):
        src_off = y * row_src
        row = mv[src_off:src_off + row_src]
        dst = out[pos:pos + row_src]
        # Convert RGB -> BGR per row.
        dst[0::3] = row[2::3]
        dst[1::3] = row[1::3]
        dst[2::3] = row[0::3]
        out[pos:pos + row_src] = dst
        pos += row_dst
    return bytes(out)


def measure_depth_point(depth_bytes, width, height, scale, intrinsic, u, v, radius=2, aligned=True):
    """Compute median depth (mm) and pinhole 3D coordinates (mm) around pixel (u, v)."""
    if not depth_bytes or width <= 0 or height <= 0:
        return {'valid': False, 'reason': '尚未收到有效深度帧'}
    if len(depth_bytes) < width * height * 2:
        return {'valid': False, 'reason': '深度帧数据长度不足'}
    iu = max(0, min(width - 1, int(round(u))))
    iv = max(0, min(height - 1, int(round(v))))
    r = max(0, min(8, int(radius)))
    sc = float(scale) if (scale and math.isfinite(scale) and scale > 0) else 1.0
    vals = []
    x0, x1 = max(0, iu - r), min(width - 1, iu + r)
    y0, y1 = max(0, iv - r), min(height - 1, iv + r)
    for y in range(y0, y1 + 1):
        row_off = y * width * 2
        for x in range(x0, x1 + 1):
            raw = struct.unpack_from('<H', depth_bytes, row_off + x * 2)[0]
            if raw > 0:
                mm = raw * sc
                if 50.0 <= mm <= 10000.0:
                    vals.append(mm)
    if not vals:
        return {
            'valid': False,
            'u': iu,
            'v': iv,
            'reason': '该点无有效深度（可能过近、反光或超出量程）',
        }
    vals.sort()
    mid = len(vals) // 2
    z_mm = vals[mid] if (len(vals) % 2 == 1) else 0.5 * (vals[mid - 1] + vals[mid])

    fx = fy = cx = cy = 0.0
    if isinstance(intrinsic, dict):
        fx = float(intrinsic.get('fx') or 0.0)
        fy = float(intrinsic.get('fy') or 0.0)
        cx = float(intrinsic.get('cx') or 0.0)
        cy = float(intrinsic.get('cy') or 0.0)
        iw = int(intrinsic.get('width') or 0)
        ih = int(intrinsic.get('height') or 0)
        if iw > 0 and ih > 0 and (iw != width or ih != height):
            sx = width / float(iw)
            sy = height / float(ih)
            fx *= sx
            cx *= sx
            fy *= sy
            cy *= sy

    if fx > 0 and fy > 0:
        x_mm = round((iu - cx) * z_mm / fx, 1)
        y_mm = round((iv - cy) * z_mm / fy, 1)
    else:
        x_mm = None
        y_mm = None

    return {
        'valid': True,
        'u': iu,
        'v': iv,
        'depth_mm': round(z_mm, 1),
        'x_mm': x_mm,
        'y_mm': y_mm,
        'samples': len(vals),
        'aligned': bool(aligned),
        'frame': 'camera_optical',
    }


class OrbbecLib:
    """Thin ctypes binding over OrbbecSDK v1 C API (OrbbecSDK.dll)."""

    def __init__(self, sdk_dir=None):
        self.sdk_dir = Path(sdk_dir) if sdk_dir else DEFAULT_SDK_DIR
        self.dll_path = self.sdk_dir / 'OrbbecSDK.dll'
        self._dll_dir_handle = None
        self.lib = None
        self._load()

    def _load(self):
        if os.name != 'nt':
            raise DepthError('OrbbecSDK 深度模块当前仅支持 Windows x64。')
        if not self.dll_path.is_file():
            raise DepthError(f'未找到 OrbbecSDK.dll（预期位置：{self.dll_path}）。')
        parent = str(self.sdk_dir.resolve())
        os.environ['PATH'] = parent + os.pathsep + os.environ.get('PATH', '')
        try:
            self._dll_dir_handle = os.add_dll_directory(parent)
        except (AttributeError, FileNotFoundError, OSError):
            self._dll_dir_handle = None
        try:
            lib = ctypes.CDLL(str(self.dll_path))
        except OSError as exc:
            raise DepthError(f'加载 OrbbecSDK.dll 失败：{exc}') from exc
        self.lib = lib
        self._bind()

    def _bind(self):
        L = self.lib
        ep = POINTER(c_void_p)
        specs = [
            # Error
            ('ob_error_message', [c_void_p], c_char_p),
            ('ob_error_function', [c_void_p], c_char_p),
            ('ob_delete_error', [c_void_p], None),
            # Logging & Context
            ('ob_set_logger_to_console', [c_int, ep], None),
            ('ob_create_context', [ep], c_void_p),
            ('ob_delete_context', [c_void_p, ep], None),
            ('ob_query_device_list', [c_void_p, ep], c_void_p),
            # Device list
            ('ob_device_list_device_count', [c_void_p, ep], c_uint32),
            ('ob_device_list_get_device_name', [c_void_p, c_uint32, ep], c_char_p),
            ('ob_device_list_get_device_vid', [c_void_p, c_uint32, ep], c_int),
            ('ob_device_list_get_device_pid', [c_void_p, c_uint32, ep], c_int),
            ('ob_device_list_get_device_serial_number', [c_void_p, c_uint32, ep], c_char_p),
            ('ob_device_list_get_device_connection_type', [c_void_p, c_uint32, ep], c_char_p),
            ('ob_delete_device_list', [c_void_p, ep], None),
            # Device & Info
            ('ob_device_get_device_info', [c_void_p, ep], c_void_p),
            ('ob_device_info_name', [c_void_p, ep], c_char_p),
            ('ob_device_info_vid', [c_void_p, ep], c_int),
            ('ob_device_info_pid', [c_void_p, ep], c_int),
            ('ob_device_info_serial_number', [c_void_p, ep], c_char_p),
            ('ob_device_info_firmware_version', [c_void_p, ep], c_char_p),
            ('ob_device_info_connection_type', [c_void_p, ep], c_char_p),
            ('ob_delete_device_info', [c_void_p, ep], None),
            ('ob_delete_device', [c_void_p, ep], None),
            # Sensor list
            ('ob_device_get_sensor_list', [c_void_p, ep], c_void_p),
            ('ob_sensor_list_get_sensor_count', [c_void_p, ep], c_uint32),
            ('ob_sensor_list_get_sensor_type', [c_void_p, c_uint32, ep], c_int),
            ('ob_delete_sensor_list', [c_void_p, ep], None),
            # Pipeline & Config
            ('ob_create_pipeline', [ep], c_void_p),
            ('ob_delete_pipeline', [c_void_p, ep], None),
            ('ob_pipeline_get_device', [c_void_p, ep], c_void_p),
            ('ob_pipeline_get_stream_profile_list', [c_void_p, c_int, ep], c_void_p),
            ('ob_get_d2c_depth_profile_list', [c_void_p, c_void_p, c_int, ep], c_void_p),
            ('ob_pipeline_start_with_config', [c_void_p, c_void_p, ep], None),
            ('ob_pipeline_stop', [c_void_p, ep], None),
            ('ob_pipeline_wait_for_frameset', [c_void_p, c_uint32, ep], c_void_p),
            ('ob_pipeline_enable_frame_sync', [c_void_p, ep], None),
            ('ob_pipeline_get_camera_param', [c_void_p, ep], OBCameraParam),
            ('ob_create_config', [ep], c_void_p),
            ('ob_delete_config', [c_void_p, ep], None),
            ('ob_config_enable_stream', [c_void_p, c_void_p, ep], None),
            ('ob_config_set_align_mode', [c_void_p, c_int, ep], None),
            ('ob_config_set_frame_aggregate_output_mode', [c_void_p, c_int, ep], None),
            # Stream profile
            ('ob_stream_profile_list_count', [c_void_p, ep], c_uint32),
            ('ob_stream_profile_list_get_profile', [c_void_p, c_int, ep], c_void_p),
            ('ob_video_stream_profile_width', [c_void_p, ep], c_uint32),
            ('ob_video_stream_profile_height', [c_void_p, ep], c_uint32),
            ('ob_video_stream_profile_fps', [c_void_p, ep], c_uint32),
            ('ob_stream_profile_format', [c_void_p, ep], c_int),
            ('ob_delete_stream_profile_list', [c_void_p, ep], None),
            ('ob_delete_stream_profile', [c_void_p, ep], None),
            # Frame
            ('ob_frameset_color_frame', [c_void_p, ep], c_void_p),
            ('ob_frameset_depth_frame', [c_void_p, ep], c_void_p),
            ('ob_frameset_ir_frame', [c_void_p, ep], c_void_p),
            ('ob_frame_data', [c_void_p, ep], c_void_p),
            ('ob_frame_data_size', [c_void_p, ep], c_uint32),
            ('ob_frame_format', [c_void_p, ep], c_int),
            ('ob_video_frame_width', [c_void_p, ep], c_uint32),
            ('ob_video_frame_height', [c_void_p, ep], c_uint32),
            ('ob_video_frame_pixel_available_bit_size', [c_void_p, ep], c_uint8),
            ('ob_depth_frame_get_value_scale', [c_void_p, ep], c_float),
            ('ob_delete_frame', [c_void_p, ep], None),
            # Filter
            ('ob_create_format_convert_filter', [ep], c_void_p),
            ('ob_format_convert_filter_set_format', [c_void_p, c_int, ep], None),
            ('ob_filter_process', [c_void_p, c_void_p, ep], c_void_p),
            ('ob_delete_filter', [c_void_p, ep], None),
        ]
        for name, argtypes, restype in specs:
            fn = getattr(L, name)
            fn.argtypes = argtypes
            fn.restype = restype

    def call(self, name, *args):
        err = c_void_p()
        fn = getattr(self.lib, name)
        res = fn(*args, byref(err))
        if err.value:
            try:
                msg = _decode_cstr(self.lib.ob_error_message(err))
                func = _decode_cstr(self.lib.ob_error_function(err))
            finally:
                self.lib.ob_delete_error(err)
            detail = f'{func}: {msg}' if func else msg
            raise DepthError(detail or f'OrbbecSDK 调用失败：{name}')
        return res

    def quiet_call(self, name, *args):
        err = c_void_p()
        try:
            fn = getattr(self.lib, name)
            res = fn(*args, byref(err))
            if err.value:
                self.lib.ob_delete_error(err)
                return None
            return res
        except Exception:
            if err.value:
                self.lib.ob_delete_error(err)
            return None


def _pick_color_profile(ob, plist, pref_fps=30):
    count = ob.call('ob_stream_profile_list_count', plist)
    if not count:
        raise DepthError('未找到可用的彩色流配置。')
    best_idx = 0
    best_score = None
    best_meta = None
    for i in range(count):
        prof = ob.call('ob_stream_profile_list_get_profile', plist, i)
        try:
            w = int(ob.call('ob_video_stream_profile_width', prof))
            h = int(ob.call('ob_video_stream_profile_height', prof))
            fps = int(ob.call('ob_video_stream_profile_fps', prof))
            fmt = int(ob.call('ob_stream_profile_format', prof))
        finally:
            ob.quiet_call('ob_delete_stream_profile', prof)

        is_mjpg = 1 if fmt == OB_FORMAT_MJPG else 0
        is_rgb_like = 1 if fmt in OB_CONVERT_TO_RGB or fmt == OB_FORMAT_RGB else 0
        res_rank = (
            4 if (w, h) == (640, 480) else
            3 if (w, h) in ((640, 400), (640, 360)) else
            2 if w == 640 else
            1 if 320 <= w <= 1280 else 0
        )
        fps_rank = -abs(fps - pref_fps)
        score = (is_mjpg, is_rgb_like, res_rank, fps_rank, -w)
        if best_score is None or score > best_score:
            best_score = score
            best_idx = i
            best_meta = (w, h, fps, fmt)
    return ob.call('ob_stream_profile_list_get_profile', plist, best_idx), best_meta


def _pick_depth_profile(ob, plist, pref_width=640, pref_fps=30):
    count = ob.call('ob_stream_profile_list_count', plist)
    if not count:
        return None, None
    best_idx = 0
    best_score = None
    best_meta = None
    for i in range(count):
        prof = ob.call('ob_stream_profile_list_get_profile', plist, i)
        try:
            w = int(ob.call('ob_video_stream_profile_width', prof))
            h = int(ob.call('ob_video_stream_profile_height', prof))
            fps = int(ob.call('ob_video_stream_profile_fps', prof))
            fmt = int(ob.call('ob_stream_profile_format', prof))
        finally:
            ob.quiet_call('ob_delete_stream_profile', prof)

        is_depth_fmt = 1 if fmt in OB_DEPTH_FORMATS else 0
        w_rank = -abs(w - pref_width)
        fps_rank = -abs(fps - pref_fps)
        score = (is_depth_fmt, w_rank, fps_rank)
        if best_score is None or score > best_score:
            best_score = score
            best_idx = i
            best_meta = (w, h, fps, fmt)
    return ob.call('ob_stream_profile_list_get_profile', plist, best_idx), best_meta


def _pick_ir_profile(ob, plist, pref_width=640, pref_fps=30):
    count = ob.call('ob_stream_profile_list_count', plist)
    if not count:
        return None, None
    best_idx = 0
    best_score = None
    best_meta = None
    for i in range(count):
        prof = ob.call('ob_stream_profile_list_get_profile', plist, i)
        try:
            w = int(ob.call('ob_video_stream_profile_width', prof))
            h = int(ob.call('ob_video_stream_profile_height', prof))
            fps = int(ob.call('ob_video_stream_profile_fps', prof))
            fmt = int(ob.call('ob_stream_profile_format', prof))
        finally:
            ob.quiet_call('ob_delete_stream_profile', prof)

        is_ir_fmt = 1 if fmt in OB_IR_FORMATS else 0
        w_rank = -abs(w - pref_width)
        fps_rank = -abs(fps - pref_fps)
        score = (is_ir_fmt, w_rank, fps_rank)
        if best_score is None or score > best_score:
            best_score = score
            best_idx = i
            best_meta = (w, h, fps, fmt)
    return ob.call('ob_stream_profile_list_get_profile', plist, best_idx), best_meta


class DepthCamera:
    """Thread-safe RGB-D streaming controller for Orbbec cameras."""

    def __init__(self, sdk_dir=None):
        self.sdk_dir = Path(sdk_dir) if sdk_dir else DEFAULT_SDK_DIR
        self._lock = threading.RLock()
        self._data_lock = threading.Lock()
        self._ob = None
        self._load_error = ''
        self._pipeline = None
        self._config = None
        self._convert_filter = None
        self._convert_fmt = None
        self._stop_evt = threading.Event()
        self._thread = None

        self._running = False
        self._error = ''
        self._device = None
        self._sensors = []
        self._align = 'sw'
        self._aligned = False
        self._color_active = False
        self._depth_active = False
        self._ir_active = False
        self._color_size = None
        self._depth_size = None
        self._ir_size = None
        self._scale = 1.0
        self._fps = 0.0
        self._last_frame_ts = 0.0
        self._frame_id = 0
        self._intrinsics = {}
        self._intr_checked = False
        self._devices_cache = []

        self._color_frame = None  # (bytes, mime, w, h, frame_id)
        self._depth_frame = None  # (bytes, w, h, scale, aligned, intr, frame_id)
        self._ir_frame = None     # (bytes, w, h, bit_depth, fmt, frame_id)
        self._color_count = 0
        self._depth_count = 0
        self._ir_count = 0

    def _ensure_lib(self):
        if self._ob is not None:
            return self._ob
        try:
            ob = OrbbecLib(self.sdk_dir)
            ob.quiet_call('ob_set_logger_to_console', OB_LOG_SEVERITY_ERROR)
            self._ob = ob
            self._load_error = ''
            return ob
        except DepthError as exc:
            self._load_error = str(exc)
            return None

    def list_devices(self):
        with self._lock:
            ob = self._ensure_lib()
            if ob is None:
                return {
                    'available': False,
                    'sdk_path': str(self.sdk_dir / 'OrbbecSDK.dll'),
                    'devices': [],
                    'error': self._load_error,
                }
            # When already streaming, return the active device to avoid contending with USB handles.
            if self._running and self._device:
                return {
                    'available': True,
                    'sdk_path': str(self.sdk_dir / 'OrbbecSDK.dll'),
                    'devices': [self._device],
                    'error': '',
                }
            ctx = None
            dlist = None
            devices = []
            try:
                ctx = ob.call('ob_create_context')
                dlist = ob.call('ob_query_device_list', ctx)
                cnt = int(ob.call('ob_device_list_device_count', dlist))
                for i in range(cnt):
                    devices.append({
                        'index': i,
                        'name': _decode_cstr(ob.quiet_call('ob_device_list_get_device_name', dlist, i)) or 'Orbbec Camera',
                        'vid': f"0x{int(ob.quiet_call('ob_device_list_get_device_vid', dlist, i) or 0):04x}",
                        'pid': f"0x{int(ob.quiet_call('ob_device_list_get_device_pid', dlist, i) or 0):04x}",
                        'serial': _decode_cstr(ob.quiet_call('ob_device_list_get_device_serial_number', dlist, i)),
                        'usb': _decode_cstr(ob.quiet_call('ob_device_list_get_device_connection_type', dlist, i)),
                    })
                self._devices_cache = devices
                return {
                    'available': True,
                    'sdk_path': str(self.sdk_dir / 'OrbbecSDK.dll'),
                    'devices': devices,
                    'error': '',
                }
            except DepthError as exc:
                return {
                    'available': True,
                    'sdk_path': str(self.sdk_dir / 'OrbbecSDK.dll'),
                    'devices': [],
                    'error': str(exc),
                }
            finally:
                if dlist:
                    ob.quiet_call('ob_delete_device_list', dlist)
                if ctx:
                    ob.quiet_call('ob_delete_context', ctx)

    def _read_device_info(self, ob, pipeline):
        dev = None
        info = None
        slist = None
        sensors = []
        try:
            dev = ob.call('ob_pipeline_get_device', pipeline)
            info = ob.call('ob_device_get_device_info', dev)
            slist = ob.quiet_call('ob_device_get_sensor_list', dev)
            if slist:
                scnt = int(ob.quiet_call('ob_sensor_list_get_sensor_count', slist) or 0)
                for i in range(scnt):
                    st = ob.quiet_call('ob_sensor_list_get_sensor_type', slist, i)
                    if st is not None:
                        sensors.append(OB_SENSOR_NAMES.get(int(st), str(st)))
            return {
                'name': _decode_cstr(ob.quiet_call('ob_device_info_name', info)) or 'Orbbec Camera',
                'serial': _decode_cstr(ob.quiet_call('ob_device_info_serial_number', info)),
                'fw': _decode_cstr(ob.quiet_call('ob_device_info_firmware_version', info)),
                'usb': _decode_cstr(ob.quiet_call('ob_device_info_connection_type', info)),
                'vid': f"0x{int(ob.quiet_call('ob_device_info_vid', info) or 0):04x}",
                'pid': f"0x{int(ob.quiet_call('ob_device_info_pid', info) or 0):04x}",
                'sensors': sensors,
            }
        except DepthError:
            return {'name': 'Orbbec Camera', 'serial': '', 'fw': '', 'usb': '', 'vid': '', 'pid': '', 'sensors': []}
        finally:
            if slist:
                ob.quiet_call('ob_delete_sensor_list', slist)
            if info:
                ob.quiet_call('ob_delete_device_info', info)
            if dev:
                ob.quiet_call('ob_delete_device', dev)

    def _read_intrinsics(self, ob, pipeline):
        try:
            param = ob.call('ob_pipeline_get_camera_param', pipeline)
        except DepthError:
            return {}
        return {
            'rgb': _intrinsic_dict(param.rgbIntrinsic),
            'depth': _intrinsic_dict(param.depthIntrinsic),
            'mirrored': bool(param.isMirrored),
        }

    def start(self, align='sw', enable_ir=True, enable_color=True, enable_depth=True):
        if align not in ALIGN_MAP:
            align = 'sw'
        if not (enable_color or enable_depth or enable_ir):
            raise DepthError('请至少选择一个图像流（RGB / 深度 / 红外）。')
        with self._lock:
            self.stop()
            ob = self._ensure_lib()
            if ob is None:
                raise DepthError(self._load_error or 'OrbbecSDK 未就绪。')

            pipeline = None
            config = None
            c_list = None
            c_prof = None
            d_list = None
            d_prof = None
            ir_list = None
            ir_prof = None
            try:
                pipeline = ob.call('ob_create_pipeline')
                dev_info = self._read_device_info(ob, pipeline)
                sensors = dev_info.get('sensors') or []
                want_color = bool(enable_color) and (not sensors or 'COLOR' in sensors)
                want_depth = bool(enable_depth) and (not sensors or 'DEPTH' in sensors)
                want_ir = bool(enable_ir) and (not sensors or 'IR' in sensors)
                if not (want_color or want_depth or want_ir):
                    raise DepthError('当前相机不支持所选传感器流。')
                active_count = int(want_color) + int(want_depth) + int(want_ir)
                is_usb2 = '2.0' in (dev_info.get('usb') or '')
                target_fps = 15 if (is_usb2 and active_count >= 3) else 30
                config = ob.call('ob_create_config')

                c_meta = None
                if want_color:
                    c_list = ob.call('ob_pipeline_get_stream_profile_list', pipeline, OB_SENSOR_COLOR)
                    c_prof, c_meta = _pick_color_profile(ob, c_list, pref_fps=target_fps)

                # Choose alignment mode and matching depth stream profile with graceful fallback.
                chosen_align = 'off'
                d_meta = None
                if want_depth:
                    if want_color and align in ('hw', 'sw'):
                        attempts = ['hw', 'sw', 'off'] if align == 'hw' else ['sw', 'off']
                    else:
                        attempts = ['off']
                    pref_w = c_meta[0] if c_meta else 640
                    for cand in attempts:
                        if cand in ('hw', 'sw'):
                            cand_list = ob.quiet_call('ob_get_d2c_depth_profile_list', pipeline, c_prof, ALIGN_MAP[cand])
                            if cand_list:
                                prof, meta = _pick_depth_profile(ob, cand_list, pref_width=pref_w, pref_fps=target_fps)
                                if prof:
                                    d_list, d_prof, d_meta = cand_list, prof, meta
                                    chosen_align = cand
                                    break
                                ob.quiet_call('ob_delete_stream_profile_list', cand_list)
                        else:
                            cand_list = ob.call('ob_pipeline_get_stream_profile_list', pipeline, OB_SENSOR_DEPTH)
                            prof, meta = _pick_depth_profile(ob, cand_list, pref_width=pref_w, pref_fps=target_fps)
                            if not prof:
                                ob.quiet_call('ob_delete_stream_profile_list', cand_list)
                                raise DepthError('未找到可用的深度流配置。')
                            d_list, d_prof, d_meta = cand_list, prof, meta
                            chosen_align = 'off'
                            break
                    if not d_prof:
                        raise DepthError('未找到匹配的深度流配置。')

                if c_prof is not None:
                    ob.call('ob_config_enable_stream', config, c_prof)
                if d_prof is not None:
                    ob.call('ob_config_enable_stream', config, d_prof)
                ir_meta = None
                if want_ir:
                    ir_list = ob.quiet_call('ob_pipeline_get_stream_profile_list', pipeline, OB_SENSOR_IR)
                    if ir_list:
                        ir_pref_w = d_meta[0] if d_meta else (c_meta[0] if c_meta else 640)
                        ir_prof, ir_meta = _pick_ir_profile(ob, ir_list, pref_width=ir_pref_w, pref_fps=target_fps)
                        if ir_prof:
                            ob.quiet_call('ob_config_enable_stream', config, ir_prof)

                if c_prof is None and d_prof is None and ir_prof is None:
                    raise DepthError('未找到可用的图像流配置。')

                ob.call('ob_config_set_align_mode', config, ALIGN_MAP[chosen_align] if (want_color and want_depth) else ALIGN_DISABLE)
                ob.quiet_call('ob_config_set_frame_aggregate_output_mode', config, OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION)
                if active_count >= 2:
                    ob.quiet_call('ob_pipeline_enable_frame_sync', pipeline)

                ir_active = False
                if ir_prof is not None and (c_prof is not None or d_prof is not None):
                    try:
                        ob.call('ob_pipeline_start_with_config', pipeline, config)
                        ir_active = True
                    except DepthError:
                        # Retry gracefully with Color/Depth only if IR conflicts with them on this model.
                        ob.quiet_call('ob_delete_config', config)
                        config = ob.call('ob_create_config')
                        if c_prof is not None:
                            ob.call('ob_config_enable_stream', config, c_prof)
                        if d_prof is not None:
                            ob.call('ob_config_enable_stream', config, d_prof)
                        ob.call('ob_config_set_align_mode', config, ALIGN_MAP[chosen_align] if (want_color and want_depth) else ALIGN_DISABLE)
                        ob.quiet_call('ob_config_set_frame_aggregate_output_mode', config, OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION)
                        ob.call('ob_pipeline_start_with_config', pipeline, config)
                        ir_active = False
                else:
                    ob.call('ob_pipeline_start_with_config', pipeline, config)
                    ir_active = ir_prof is not None

                intr = self._read_intrinsics(ob, pipeline)

                self._pipeline = pipeline
                self._config = config
                self._device = dev_info
                self._sensors = sensors
                self._align = chosen_align
                self._aligned = (want_color and want_depth and chosen_align in ('sw', 'hw'))
                self._color_active = c_prof is not None
                self._depth_active = d_prof is not None
                self._ir_active = ir_active
                self._color_size = [c_meta[0], c_meta[1]] if c_meta else None
                self._depth_size = [d_meta[0], d_meta[1]] if d_meta else None
                self._ir_size = [ir_meta[0], ir_meta[1]] if (ir_active and ir_meta) else None
                self._scale = 1.0
                self._fps = 0.0
                self._last_frame_ts = 0.0
                self._frame_id = 0
                self._color_count = 0
                self._depth_count = 0
                self._ir_count = 0
                self._intrinsics = intr
                self._intr_checked = False
                self._error = ''
                self._running = True
                self._stop_evt.clear()
                with self._data_lock:
                    self._color_frame = None
                    self._depth_frame = None
                    self._ir_frame = None

                t = threading.Thread(target=self._loop, name='orbbec-depth', daemon=True)
                self._thread = t
                t.start()
                return self.status(scan=False)
            except Exception as exc:
                self._error = str(exc)
                if config:
                    ob.quiet_call('ob_delete_config', config)
                if pipeline:
                    ob.quiet_call('ob_pipeline_stop', pipeline)
                    ob.quiet_call('ob_delete_pipeline', pipeline)
                self._pipeline = None
                self._config = None
                self._running = False
                if isinstance(exc, DepthError):
                    raise
                raise DepthError(f'启动奥比中光深度流失败：{exc}') from exc
            finally:
                if c_prof:
                    ob.quiet_call('ob_delete_stream_profile', c_prof)
                if c_list:
                    ob.quiet_call('ob_delete_stream_profile_list', c_list)
                if d_prof:
                    ob.quiet_call('ob_delete_stream_profile', d_prof)
                if d_list:
                    ob.quiet_call('ob_delete_stream_profile_list', d_list)
                if ir_prof:
                    ob.quiet_call('ob_delete_stream_profile', ir_prof)
                if ir_list:
                    ob.quiet_call('ob_delete_stream_profile_list', ir_list)

    def _convert_color(self, ob, frame, fmt, w, h):
        size = int(ob.call('ob_frame_data_size', frame))
        ptr = ob.call('ob_frame_data', frame)
        if not ptr or size <= 0:
            return None
        if fmt == OB_FORMAT_MJPG:
            return ctypes.string_at(ptr, size), 'image/jpeg'
        if fmt == OB_FORMAT_RGB:
            raw = ctypes.string_at(ptr, size)
            return encode_rgb_bmp(raw, w, h), 'image/bmp'
        conv_enum = OB_CONVERT_TO_RGB.get(fmt)
        if conv_enum is None:
            return None
        if self._convert_filter is None:
            self._convert_filter = ob.call('ob_create_format_convert_filter')
            self._convert_fmt = None
        if self._convert_fmt != conv_enum:
            ob.call('ob_format_convert_filter_set_format', self._convert_filter, conv_enum)
            self._convert_fmt = conv_enum
        rgb_frame = ob.quiet_call('ob_filter_process', self._convert_filter, frame)
        if not rgb_frame:
            return None
        try:
            rsize = int(ob.call('ob_frame_data_size', rgb_frame))
            rptr = ob.call('ob_frame_data', rgb_frame)
            if not rptr or rsize < w * h * 3:
                return None
            raw = ctypes.string_at(rptr, rsize)
            return encode_rgb_bmp(raw, w, h), 'image/bmp'
        finally:
            ob.quiet_call('ob_delete_frame', rgb_frame)

    def _loop(self):
        ob = self._ob
        pipeline = self._pipeline
        win_start = time.monotonic()
        win_count = 0
        try:
            while not self._stop_evt.is_set():
                frameset = None
                try:
                    frameset = ob.call('ob_pipeline_wait_for_frameset', pipeline, 200)
                except DepthError as exc:
                    if not self._stop_evt.is_set():
                        self._error = str(exc)
                    time.sleep(0.05)
                    continue
                if not frameset:
                    continue
                c_frame = None
                d_frame = None
                ir_frame = None
                try:
                    c_frame = ob.quiet_call('ob_frameset_color_frame', frameset) if self._color_active else None
                    d_frame = ob.quiet_call('ob_frameset_depth_frame', frameset) if self._depth_active else None
                    ir_frame = ob.quiet_call('ob_frameset_ir_frame', frameset) if self._ir_active else None
                    if not c_frame and not d_frame and not ir_frame:
                        continue

                    next_id = self._frame_id + 1
                    color_entry = None
                    depth_entry = None
                    ir_entry = None

                    if c_frame:
                        cw = int(ob.call('ob_video_frame_width', c_frame))
                        ch = int(ob.call('ob_video_frame_height', c_frame))
                        cfmt = int(ob.call('ob_frame_format', c_frame))
                        conv = self._convert_color(ob, c_frame, cfmt, cw, ch)
                        if conv:
                            cbytes, cmime = conv
                            color_entry = (cbytes, cmime, cw, ch, next_id)
                            self._color_size = [cw, ch]

                    if d_frame:
                        dw = int(ob.call('ob_video_frame_width', d_frame))
                        dh = int(ob.call('ob_video_frame_height', d_frame))
                        dsize = int(ob.call('ob_frame_data_size', d_frame))
                        dptr = ob.call('ob_frame_data', d_frame)
                        scale = float(ob.quiet_call('ob_depth_frame_get_value_scale', d_frame) or 1.0)
                        if not (math.isfinite(scale) and scale > 0):
                            scale = 1.0
                        if dptr and dsize >= dw * dh * 2:
                            dbytes = ctypes.string_at(dptr, dw * dh * 2)
                            self._depth_size = [dw, dh]
                            self._scale = scale
                            if not self._intr_checked:
                                self._intr_checked = True
                                active_k = 'rgb' if self._aligned else 'depth'
                                cur_fx = float((self._intrinsics.get(active_k) or {}).get('fx') or 0.0)
                                if cur_fx <= 0:
                                    fresh_intr = self._read_intrinsics(ob, pipeline)
                                    if fresh_intr:
                                        self._intrinsics = fresh_intr
                            active_intr = self._intrinsics.get('rgb' if self._aligned else 'depth') or {}
                            depth_entry = (dbytes, dw, dh, scale, self._aligned, active_intr, next_id)

                    if ir_frame:
                        iw = int(ob.call('ob_video_frame_width', ir_frame))
                        ih = int(ob.call('ob_video_frame_height', ir_frame))
                        isize = int(ob.call('ob_frame_data_size', ir_frame))
                        iptr = ob.call('ob_frame_data', ir_frame)
                        ifmt = int(ob.call('ob_frame_format', ir_frame))
                        bpp = 1 if ifmt == OB_FORMAT_Y8 else 2
                        bits = int(ob.quiet_call('ob_video_frame_pixel_available_bit_size', ir_frame) or (8 if bpp == 1 else 16))
                        if iptr and isize >= iw * ih * bpp:
                            ibytes = ctypes.string_at(iptr, iw * ih * bpp)
                            self._ir_size = [iw, ih]
                            ir_entry = (ibytes, iw, ih, bits, OB_FORMAT_NAMES.get(ifmt, str(ifmt)), next_id)

                    with self._data_lock:
                        if color_entry is not None:
                            self._color_frame = color_entry
                            self._color_count += 1
                        if depth_entry is not None:
                            self._depth_frame = depth_entry
                            self._depth_count += 1
                        if ir_entry is not None:
                            self._ir_frame = ir_entry
                            self._ir_count += 1
                        self._frame_id = next_id

                    win_count += 1
                    now = time.monotonic()
                    self._last_frame_ts = now
                    dt = now - win_start
                    if dt >= 0.8:
                        self._fps = round(win_count / dt, 1)
                        win_start = now
                        win_count = 0
                except Exception as exc:
                    if not self._stop_evt.is_set():
                        self._error = f'深度帧处理异常：{exc}'
                finally:
                    if ir_frame:
                        ob.quiet_call('ob_delete_frame', ir_frame)
                    if d_frame:
                        ob.quiet_call('ob_delete_frame', d_frame)
                    if c_frame:
                        ob.quiet_call('ob_delete_frame', c_frame)
                    ob.quiet_call('ob_delete_frame', frameset)
        finally:
            self._running = False

    def stop(self):
        with self._lock:
            self._stop_evt.set()
            t = self._thread
            self._thread = None
            if t and t.is_alive() and t is not threading.current_thread():
                t.join(timeout=2.0)
            ob = self._ob
            if ob:
                if self._convert_filter:
                    ob.quiet_call('ob_delete_filter', self._convert_filter)
                    self._convert_filter = None
                    self._convert_fmt = None
                if self._pipeline:
                    ob.quiet_call('ob_pipeline_stop', self._pipeline)
                    ob.quiet_call('ob_delete_pipeline', self._pipeline)
                    self._pipeline = None
                if self._config:
                    ob.quiet_call('ob_delete_config', self._config)
                    self._config = None
            self._running = False
            self._color_active = False
            self._depth_active = False
            self._ir_active = False
            self._fps = 0.0
            self._last_frame_ts = 0.0
            with self._data_lock:
                self._color_frame = None
                self._depth_frame = None
                self._ir_frame = None
                self._color_count = 0
                self._depth_count = 0
                self._ir_count = 0

    def status(self, scan=False):
        devices = self._devices_cache
        err = self._error
        avail = (self._ob is not None) or self.dll_path_exists()
        if scan:
            info = self.list_devices()
            avail = info['available']
            devices = info['devices']
            if info['error'] and not self._running:
                err = info['error']
        elif not avail and not err:
            err = self._load_error or f'未找到 OrbbecSDK.dll（{self.sdk_dir / "OrbbecSDK.dll"}）'
        live_fps = self._fps
        if self._running and self._last_frame_ts > 0 and (time.monotonic() - self._last_frame_ts) > 2.5:
            live_fps = 0.0
        return {
            'available': avail,
            'running': self._running,
            'error': err,
            'device': self._device,
            'sensors': self._sensors,
            'align': self._align,
            'aligned': self._aligned,
            'color_active': self._color_active,
            'depth_active': self._depth_active,
            'ir_active': self._ir_active,
            'color_size': self._color_size,
            'depth_size': self._depth_size,
            'ir_size': self._ir_size,
            'scale': self._scale,
            'fps': live_fps,
            'frame_id': self._frame_id,
            'stream_counts': {
                'color': self._color_count,
                'depth': self._depth_count,
                'ir': self._ir_count,
            },
            'intrinsics': self._intrinsics,
            'devices': devices,
        }

    def dll_path_exists(self):
        return (self.sdk_dir / 'OrbbecSDK.dll').is_file()

    def get_color(self):
        with self._data_lock:
            return self._color_frame

    def get_depth(self):
        with self._data_lock:
            return self._depth_frame

    def get_ir(self):
        with self._data_lock:
            return self._ir_frame

    def measure(self, u=None, v=None, nx=None, ny=None, radius=2):
        frame = self.get_depth()
        if not frame:
            raise DepthError('尚未收到深度帧，请先开启 Dabai 深度流。')
        dbytes, dw, dh, scale, aligned, intr, _ = frame
        if u is not None and v is not None:
            px, py = float(u), float(v)
        elif nx is not None and ny is not None:
            px, py = float(nx) * (dw - 1), float(ny) * (dh - 1)
        else:
            px, py = (dw - 1) * 0.5, (dh - 1) * 0.5
        return measure_depth_point(dbytes, dw, dh, scale, intr, px, py, radius=radius, aligned=aligned)
