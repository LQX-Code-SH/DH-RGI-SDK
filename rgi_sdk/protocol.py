"""Modbus-RTU 帧编解码与大寰 RGI 协议数值工具。

依据：《RGI系列-产品操作手册_V3.1-250701》第 2 章（RS485 / Modbus-RTU 协议）。
报文格式（功能码 0x03 读 / 0x06 写单个寄存器）：
    写：ID | 0x06 | 寄存器高 | 寄存器低 | 数据高 | 数据低 | CRC低 | CRC高
    读：ID | 0x03 | 寄存器高 | 寄存器低 | 00 | 01 | CRC低 | CRC高
    CRC 为 Modbus CRC-16（多项式 0xA001，初值 0xFFFF），低字节在前。
"""
from __future__ import annotations

from typing import List

FUNC_READ_HOLDING = 0x03
FUNC_WRITE_SINGLE = 0x06


class RGIError(Exception):
    """所有 RGI SDK 错误的基类。"""


class RGIProtocolError(RGIError):
    """响应帧格式、CRC 或回显不匹配。"""


class RGITimeoutError(RGIError):
    """等待设备响应或动作完成超时。"""


class RGIException(RGIError):
    """设备返回 Modbus 异常响应（功能码最高位置 1）。"""

    def __init__(self, function_code: int, exception_code: int):
        self.function_code = function_code
        self.exception_code = exception_code
        super().__init__(
            f"Modbus exception: function=0x{function_code:02X}, "
            f"code=0x{exception_code:02X}"
        )


def crc16_modbus(data: bytes) -> int:
    """计算 Modbus RTU CRC-16（返回 16 位整数，发送时低字节在前）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(payload: bytes) -> bytes:
    crc = crc16_modbus(payload)
    return bytes(payload) + bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def check_crc(frame: bytes) -> bool:
    if len(frame) < 4:
        return False
    expect = crc16_modbus(frame[:-2])
    got = frame[-2] | (frame[-1] << 8)
    return expect == got


def build_read_request(dev_id: int, register: int, count: int = 1,
                       function: int = FUNC_READ_HOLDING) -> bytes:
    if not 0 <= dev_id <= 247:
        raise ValueError(f"dev_id out of range 0..247: {dev_id}")
    if not 0 <= register <= 0xFFFF:
        raise ValueError(f"register out of range 0..0xFFFF: {register}")
    if not 1 <= count <= 125:
        raise ValueError(f"register count out of range 1..125: {count}")
    payload = bytes((
        dev_id,
        function,
        (register >> 8) & 0xFF,
        register & 0xFF,
        (count >> 8) & 0xFF,
        count & 0xFF,
    ))
    return append_crc(payload)


def build_write_single_request(dev_id: int, register: int, value: int) -> bytes:
    if not 0 <= dev_id <= 247:
        raise ValueError(f"dev_id out of range 0..247: {dev_id}")
    if not 0 <= register <= 0xFFFF:
        raise ValueError(f"register out of range 0..0xFFFF: {register}")
    value &= 0xFFFF
    payload = bytes((
        dev_id,
        FUNC_WRITE_SINGLE,
        (register >> 8) & 0xFF,
        register & 0xFF,
        (value >> 8) & 0xFF,
        value & 0xFF,
    ))
    return append_crc(payload)


def parse_read_response(frame: bytes, dev_id: int,
                        function: int = FUNC_READ_HOLDING) -> List[int]:
    """解析读保持寄存器响应，返回 16 位寄存器值列表。"""
    if len(frame) < 5:
        raise RGIProtocolError(f"read response too short: {frame.hex(' ')}")
    if not check_crc(frame):
        raise RGIProtocolError(f"CRC mismatch in response: {frame.hex(' ')}")
    if frame[0] != dev_id:
        raise RGIProtocolError(
            f"unexpected device id: got {frame[0]}, expected {dev_id}"
        )
    if frame[1] == (function | 0x80):
        raise RGIException(function, frame[2])
    if frame[1] != function:
        raise RGIProtocolError(f"unexpected function code: 0x{frame[1]:02X}")
    byte_count = frame[2]
    if byte_count % 2:
        raise RGIProtocolError(f"odd byte count: {byte_count}")
    if len(frame) != 3 + byte_count + 2:
        raise RGIProtocolError(
            f"frame length {len(frame)} does not match byte count {byte_count}"
        )
    data = frame[3:3 + byte_count]
    return [
        (data[i] << 8) | data[i + 1]
        for i in range(0, byte_count, 2)
    ]


def parse_write_response(frame: bytes, dev_id: int, register: int,
                         value: int) -> None:
    """校验写单个寄存器响应（设备原样回显请求帧）。"""
    if len(frame) >= 5 and frame[1] == (FUNC_WRITE_SINGLE | 0x80):
        if check_crc(frame):
            raise RGIException(FUNC_WRITE_SINGLE, frame[2])
    if not check_crc(frame):
        raise RGIProtocolError(f"CRC mismatch in response: {frame.hex(' ')}")
    expect = build_write_single_request(dev_id, register, value)
    if frame != expect:
        raise RGIProtocolError(
            f"write response mismatch: got {frame.hex(' ')} "
            f"expected {expect.hex(' ')}"
        )


def u16_to_s16(value: int) -> int:
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def s16_to_u16(value: int) -> int:
    if not -32768 <= value <= 32767:
        raise ValueError(f"signed 16-bit value out of range: {value}")
    return value & 0xFFFF


def encode_absolute_angle(angle: int):
    """把绝对角度（度）拆成手册定义的 (低位, 高位) 两个 16 位寄存器值。

    手册定义：实际角度 = 低位 + 高位 * 32768，
    低位范围 -32768..32767，高位范围 -160..160（低位溢出个数）。
    在 -32768..32767 内高位恒为 0，因此普通角度只需写 0x0105 低位。
    """
    if not isinstance(angle, int):
        raise TypeError(f"angle must be int, got {type(angle).__name__}")
    if -32768 <= angle <= 32767:
        return angle, 0
    if angle > 32767:
        high = angle // 32768
    else:
        high = -((-angle - 1) // 32768)
    low = angle - high * 32768
    if not (-32768 <= low <= 32767):
        raise ValueError(f"internal error: low out of range for {angle}")
    if not (-160 <= high <= 160):
        raise ValueError(
            f"absolute angle out of range (-5275648..5275647 deg): {angle}"
        )
    return low, high


def decode_absolute_angle(low_u16: int, high_u16: int) -> int:
    return u16_to_s16(low_u16) + u16_to_s16(high_u16) * 32768
