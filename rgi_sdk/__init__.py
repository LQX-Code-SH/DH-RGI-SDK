"""DH-Robotics RGI 系列夹爪 Python SDK（RS-485 / Modbus-RTU）。"""
from .gripper import RGIGripper, scan_bus
from .protocol import (
    RGIError,
    RGIException,
    RGIProtocolError,
    RGITimeoutError,
    append_crc,
    build_read_request,
    build_write_single_request,
    check_crc,
    crc16_modbus,
    decode_absolute_angle,
    encode_absolute_angle,
)
from .registers import (
    ErrorCode,
    GripStatus,
    InitMode,
    InitStatus,
    RotateInitStatus,
    RotateStatus,
)
from .transport import SerialTransport, Transport

__version__ = "0.1.0"

__all__ = [
    "RGIGripper",
    "scan_bus",
    "SerialTransport",
    "Transport",
    "RGIError",
    "RGIException",
    "RGIProtocolError",
    "RGITimeoutError",
    "check_crc",
    "append_crc",
    "crc16_modbus",
    "build_read_request",
    "build_write_single_request",
    "encode_absolute_angle",
    "decode_absolute_angle",
    "InitMode",
    "InitStatus",
    "GripStatus",
    "ErrorCode",
    "RotateInitStatus",
    "RotateStatus",
]
