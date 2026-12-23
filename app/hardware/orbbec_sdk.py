"""OrbbecSDK v1 pure-stdlib ctypes C-API constants, ABI structures, and DLL binding."""
from __future__ import annotations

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
import os
from pathlib import Path
from typing import Any

from core.config import DEFAULT_ORBBEC_SDK_DIR
from core.errors import DepthError

# Sensor types (libobsensor/h/ObTypes.h)
OB_SENSOR_IR = 1
OB_SENSOR_COLOR = 2
OB_SENSOR_DEPTH = 3
OB_SENSOR_ACCEL = 4
OB_SENSOR_GYRO = 5
OB_SENSOR_IR_LEFT = 6
OB_SENSOR_IR_RIGHT = 7

OB_SENSOR_NAMES: dict[int, str] = {
    OB_SENSOR_IR: 'IR',
    OB_SENSOR_COLOR: 'COLOR',
    OB_SENSOR_DEPTH: 'DEPTH',
    OB_SENSOR_ACCEL: 'ACCEL',
    OB_SENSOR_GYRO: 'GYRO',
    OB_SENSOR_IR_LEFT: 'IR_LEFT',
    OB_SENSOR_IR_RIGHT: 'IR_RIGHT',
}

# Stream formats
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

OB_FORMAT_NAMES: dict[int, str] = {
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

OB_DEPTH_FORMATS: tuple[int, ...] = (
    OB_FORMAT_Y16,
    OB_FORMAT_Z16,
    OB_FORMAT_Y11,
    OB_FORMAT_Y12,
    OB_FORMAT_Y14,
    OB_FORMAT_RLE,
    OB_FORMAT_RVL,
)
OB_IR_FORMATS: tuple[int, ...] = (
    OB_FORMAT_Y10,
    OB_FORMAT_Y16,
    OB_FORMAT_Y8,
    OB_FORMAT_Y12,
    OB_FORMAT_Y14,
)

FORMAT_YUYV_TO_RGB = 0
FORMAT_I420_TO_RGB = 1
FORMAT_NV21_TO_RGB = 2
FORMAT_NV12_TO_RGB = 3
FORMAT_MJPG_TO_RGB = 7
FORMAT_UYVY_TO_RGB = 10
FORMAT_BGR_TO_RGB = 11

OB_CONVERT_TO_RGB: dict[int, int] = {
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

ALIGN_MAP: dict[str, int] = {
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


def decode_cstr(ptr: bytes | None) -> str:
    """Decode a nullable C string pointer returned by OrbbecSDK."""
    if not ptr:
        return ''
    return ptr.decode('utf-8', errors='replace').strip()


def intrinsic_dict(intr: OBCameraIntrinsic) -> dict[str, Any]:
    """Serialize an ``OBCameraIntrinsic`` struct into a JSON-friendly dictionary."""
    return {
        'fx': round(float(intr.fx), 4),
        'fy': round(float(intr.fy), 4),
        'cx': round(float(intr.cx), 4),
        'cy': round(float(intr.cy), 4),
        'width': int(intr.width),
        'height': int(intr.height),
    }


class OrbbecLib:
    """Thin ctypes binding over OrbbecSDK v1 C API (``OrbbecSDK.dll``)."""

    def __init__(self, sdk_dir: Path | str | None = None) -> None:
        self.sdk_dir = Path(sdk_dir) if sdk_dir else DEFAULT_ORBBEC_SDK_DIR
        self.dll_path = self.sdk_dir / 'OrbbecSDK.dll'
        self._dll_dir_handle: Any = None
        self.lib: Any = None
        self._load()

    def _load(self) -> None:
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

    def _bind(self) -> None:
        lib = self.lib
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
            fn = getattr(lib, name)
            fn.argtypes = argtypes
            fn.restype = restype

    def call(self, name: str, *args: Any) -> Any:
        err = c_void_p()
        fn = getattr(self.lib, name)
        res = fn(*args, byref(err))
        if err.value:
            try:
                msg = decode_cstr(self.lib.ob_error_message(err))
                func = decode_cstr(self.lib.ob_error_function(err))
            finally:
                self.lib.ob_delete_error(err)
            detail = f'{func}: {msg}' if func else msg
            raise DepthError(detail or f'OrbbecSDK 调用失败：{name}')
        return res

    def quiet_call(self, name: str, *args: Any) -> Any:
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
