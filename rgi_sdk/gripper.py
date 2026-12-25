"""RGI 系列夹爪高层控制接口（RS-485 / Modbus-RTU）。"""
from __future__ import annotations

import threading
import time
from typing import List, Optional, Union

from . import registers as R
from .protocol import (
    RGIException,
    RGIProtocolError,
    RGITimeoutError,
    build_read_request,
    build_write_single_request,
    decode_absolute_angle,
    encode_absolute_angle,
    parse_read_response,
    parse_write_response,
    s16_to_u16,
)
from .transport import SerialTransport, Transport


class RGIGripper:
    """大寰 RGI 系列电动旋转夹爪。

    默认串口参数：115200 8N1，从站 ID 1（与手册 2.2 节一致）。
    注意：``close()`` 是“夹爪闭合”动作；断开串口请用 ``disconnect()``。
    """

    #: 位置寄存器 0..1000‰ 的端点约定（已实机确认：0=闭合，1000=张开）
    OPEN_PERMILLE = 1000
    CLOSE_PERMILLE = 0

    def __init__(self, port: Optional[str] = None, dev_id: int = 1,
                 baudrate: int = 115200, timeout: float = 0.2,
                 retries: int = 2,
                 transport: Optional[Transport] = None, **serial_kwargs):
        if transport is None:
            if not port:
                raise ValueError("必须提供 port 或 transport")
            transport = SerialTransport(
                port, baudrate=baudrate, timeout=timeout, **serial_kwargs
            )
        self.transport = transport
        self.dev_id = dev_id
        self.timeout = timeout
        self.retries = max(0, int(retries))
        # 记录本会话写过的绝对角度高位，用于在需要时清零，避免高位残留
        self._angle_high_written: Optional[int] = None
        # RS-485 半双工：所有串口事务必须串行化（可重入，便于等待循环内复用）
        self._lock = threading.RLock()

    # ---- 生命周期 ----
    def disconnect(self) -> None:
        with self._lock:
            self.transport.close()

    def __enter__(self) -> "RGIGripper":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.disconnect()

    # ---- 底层收发 ----
    def _read_exact(self, size: int, deadline: float) -> bytes:
        buf = bytearray()
        while len(buf) < size:
            chunk = self.transport.read(size - len(buf))
            if chunk:
                buf.extend(chunk)
            else:
                if time.monotonic() >= deadline:
                    raise RGITimeoutError(
                        f"timeout waiting for {size} bytes "
                        f"(got {len(buf)}: {bytes(buf).hex(' ') or '-'})"
                    )
                time.sleep(0.002)
        return bytes(buf)

    def _read_frame(self, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        header = self._read_exact(2, deadline)
        frame = bytearray(header)
        func = frame[1]
        if func & 0x80:
            frame.extend(self._read_exact(3, deadline))
        elif func in (0x03, 0x04):
            byte_count = self._read_exact(1, deadline)
            frame.extend(byte_count)
            frame.extend(self._read_exact(byte_count[0] + 2, deadline))
        elif func == 0x06:
            frame.extend(self._read_exact(6, deadline))
        else:
            raise RGIProtocolError(f"unsupported function code: 0x{func:02X}")
        return bytes(frame)

    def _transact_read_registers(self, register: int, count: int = 1) -> List[int]:
        """读连续寄存器；超时或帧错误按 self.retries 自动重试。

        Modbus 异常响应（RGIException）不重试。
        """
        if count < 1 or count > 125:
            raise ValueError(f"register count out of range 1..125: {count}")
        request = build_read_request(self.dev_id, register, count)
        attempts = self.retries + 1
        with self._lock:
            for attempt in range(attempts):
                try:
                    self.transport.reset_input_buffer()
                    self.transport.write(request)
                    response = self._read_frame(self.timeout)
                    values = parse_read_response(response, self.dev_id)
                    if len(values) != count:
                        raise RGIProtocolError(
                            f"expected {count} registers, got {len(values)}"
                        )
                    return values
                except (RGITimeoutError, RGIProtocolError):
                    if attempt + 1 >= attempts:
                        raise
                    time.sleep(0.02)
        raise RGITimeoutError("unreachable")  # pragma: no cover

    def _transact_read(self, register: int) -> int:
        return self._transact_read_registers(register, 1)[0]

    def _transact_write(self, register: int, value: int) -> None:
        value &= 0xFFFF
        request = build_write_single_request(self.dev_id, register, value)
        with self._lock:
            self.transport.reset_input_buffer()
            self.transport.write(request)
            response = self._read_frame(self.timeout)
            parse_write_response(response, self.dev_id, register, value)

    # ---- 原始寄存器访问 ----
    def read_register(self, register: int) -> int:
        return self._transact_read(register)

    def read_registers(self, register: int, count: int = 1) -> List[int]:
        """读取连续 count 个寄存器，返回 16 位无符号值列表。"""
        return self._transact_read_registers(register, count)

    def write_register(self, register: int, value: int) -> None:
        self._transact_write(register, value)

    # ---- 初始化 ----
    def initialize(self, mode: Union[R.InitMode, int] = R.InitMode.BOTH) -> None:
        """写 0x0100 触发初始化。

        注意：旋转夹爪必须先旋转初始化再夹持初始化（手册 2.3.3.1/2.3.3.14）。
        mode=BOTH(0x01) 同时完成两者；使用 GRIPPER(0x02) 前应确保旋转已初始化。
        """
        mode_value = int(mode)
        if mode_value not in {m.value for m in R.InitMode}:
            raise ValueError(f"unsupported init mode: 0x{mode_value:02X}")
        self._transact_write(R.REG_INIT, mode_value)

    def initialize_and_wait(self, mode: Union[R.InitMode, int] = R.InitMode.BOTH,
                            timeout: float = 10.0, poll_interval: float = 0.1
                            ) -> R.InitStatus:
        self.initialize(mode)
        return self.wait_until_initialized(timeout, poll_interval)

    def recalibrate(self, save: bool = True,
                    timeout: float = 10.0, poll_interval: float = 0.1
                    ) -> R.InitStatus:
        """更换指尖后重新标定行程（0xA5），默认同时写保存。"""
        self.initialize(R.InitMode.RECALIBRATE)
        status = self.wait_until_initialized(timeout, poll_interval)
        if save:
            self.save()
        return status

    def wait_until_initialized(self, timeout: float = 10.0,
                               poll_interval: float = 0.1) -> R.InitStatus:
        """轮询 0x0200 直到初始化成功（=1），超时抛 RGITimeoutError。"""
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self._transact_read(R.REG_INIT_STATUS)
            if last == R.InitStatus.INITIALIZED:
                return R.InitStatus.INITIALIZED
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"gripper not initialized within {timeout}s (last status={last})"
        )

    def get_init_status(self):
        raw = self._transact_read(R.REG_INIT_STATUS)
        try:
            return R.InitStatus(raw)
        except ValueError:
            return raw

    # ---- 夹持控制 ----
    def set_force(self, percent: int) -> None:
        if not 20 <= percent <= 100:
            raise ValueError(f"force out of range 20..100%: {percent}")
        self._transact_write(R.REG_FORCE, percent)

    def set_speed(self, percent: int) -> None:
        if not 1 <= percent <= 100:
            raise ValueError(f"speed out of range 1..100%: {percent}")
        self._transact_write(R.REG_SPEED, percent)

    def set_position(self, permille: int) -> None:
        """位置 0..1000‰（0 闭合 / 1000 张开），写入即触发运动。"""
        if not isinstance(permille, int) or not 0 <= permille <= 1000:
            raise ValueError(f"position out of range 0..1000 permille: {permille}")
        self._transact_write(R.REG_POSITION, permille)

    def set_position_percent(self, percent: float) -> None:
        if not 0.0 <= percent <= 100.0:
            raise ValueError(f"position out of range 0..100%: {percent}")
        self.set_position(int(round(percent * 10)))

    def move(self, permille: int, force: Optional[int] = None,
             speed: Optional[int] = None, wait: bool = False,
             timeout: float = 5.0):
        """按需先写力/速度，再写位置触发运动。wait=True 等待动作结束。"""
        # 多次寄存器写作为原子命令发送（RLock 可重入），等待阶段不持锁
        with self._lock:
            if force is not None:
                self.set_force(force)
            if speed is not None:
                self.set_speed(speed)
            self.set_position(permille)
        if wait:
            return self.wait_for_move(timeout)
        return None

    def open(self, wait: bool = False, timeout: float = 5.0):
        """移动到张开端点 1000‰（已实机确认）。"""
        return self.move(self.OPEN_PERMILLE, wait=wait, timeout=timeout)

    def close(self, wait: bool = False, timeout: float = 5.0):
        """移动到闭合端点 0‰（已实机确认）。"""
        return self.move(self.CLOSE_PERMILLE, wait=wait, timeout=timeout)

    def get_position_permille(self) -> int:
        return self._transact_read(R.REG_POSITION_FEEDBACK)

    def get_position_percent(self) -> float:
        return self.get_position_permille() / 10.0

    def get_grip_status(self):
        raw = self._transact_read(R.REG_GRIP_STATUS)
        try:
            return R.GripStatus(raw)
        except ValueError:
            return raw

    def wait_for_move(self, timeout: float = 5.0,
                      poll_interval: float = 0.05):
        """等待夹持运动结束，返回最终状态（ARRIVED/GRIPPED/DROPPED）。

        采用连续两次相同非运动状态确认，避免刚写入时读到上一次的旧状态。
        """
        deadline = time.monotonic() + timeout
        last = None
        stable = 0
        while time.monotonic() < deadline:
            raw = self._transact_read(R.REG_GRIP_STATUS)
            if raw == R.GripStatus.MOVING:
                stable = 0
                last = None
            elif raw == R.GripStatus.DROPPED:
                return R.GripStatus.DROPPED
            else:
                if raw == last:
                    stable += 1
                else:
                    last = raw
                    stable = 1
                if stable >= 2:
                    try:
                        return R.GripStatus(raw)
                    except ValueError:
                        return raw
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"gripper move not finished within {timeout}s (last status={last})"
        )

    def is_gripped(self) -> bool:
        return self.get_grip_status() == R.GripStatus.GRIPPED

    def wait_until_gripped(self, timeout: float = 5.0) -> bool:
        """等待运动结束并返回是否夹住物体。"""
        return self.wait_for_move(timeout) == R.GripStatus.GRIPPED

    def get_error(self):
        raw = self._transact_read(R.REG_ERROR_FEEDBACK)
        try:
            return R.ErrorCode(raw)
        except ValueError:
            return raw

    # ---- 旋转控制 ----
    def set_rotate_speed(self, percent: int) -> None:
        if not 1 <= percent <= 100:
            raise ValueError(f"rotate speed out of range 1..100%: {percent}")
        self._transact_write(R.REG_ROTATE_SPEED, percent)

    def set_rotate_force(self, percent: int) -> None:
        if not 20 <= percent <= 100:
            raise ValueError(f"rotate force out of range 20..100%: {percent}")
        self._transact_write(R.REG_ROTATE_FORCE, percent)

    def rotate_to(self, angle: int, speed: Optional[int] = None,
                  force: Optional[int] = None, wait: bool = False,
                  timeout: float = 10.0):
        """旋转到绝对角度（°），顺时针为正、逆时针为负，范围约 ±524 万度。

        普通范围 -32768..32767 只写低位 0x0105；超出范围才写高位 0x0106。
        """
        low, high = encode_absolute_angle(angle)
        with self._lock:
            if speed is not None:
                self.set_rotate_speed(speed)
            if force is not None:
                self.set_rotate_force(force)
            high_needs_write = high != 0 or (
                self._angle_high_written not in (None, 0)
            )
            if high_needs_write:
                self._transact_write(R.REG_ANGLE_HIGH, s16_to_u16(high))
                self._angle_high_written = high
            self._transact_write(R.REG_ANGLE_LOW, s16_to_u16(low))
        if wait:
            return self.wait_for_rotate(timeout)
        return None

    def rotate_relative(self, angle: int, speed: Optional[int] = None,
                        force: Optional[int] = None, wait: bool = False,
                        timeout: float = 10.0):
        """相对当前角度旋转（-32768..32767°），动作完成后寄存器自动归 0。"""
        if not -32768 <= angle <= 32767:
            raise ValueError(f"relative angle out of range -32768..32767: {angle}")
        with self._lock:
            if speed is not None:
                self.set_rotate_speed(speed)
            if force is not None:
                self.set_rotate_force(force)
            self._transact_write(R.REG_RELATIVE_ANGLE, s16_to_u16(angle))
        if wait:
            return self.wait_for_rotate(timeout)
        return None

    def rotate_stop(self) -> None:
        self._transact_write(R.REG_ROTATE_STOP, 1)

    def reset_rotate(self, mode: Union[str, int] = "multi_turn") -> None:
        """复位旋转角度。

        mode='multi_turn' / 0x01：仅把累计角度软件复位到 ±360° 内，不运动；
        mode='home' / 0xA5：实际旋转到 0° 位置并清零角度。
        """
        if isinstance(mode, str):
            key = mode.lower()
            if key in ("multi_turn", "soft", "range"):
                value = 0x01
            elif key in ("home", "zero"):
                value = 0xA5
            else:
                raise ValueError(f"unknown reset mode: {mode}")
        else:
            value = int(mode)
            if value not in (0x01, 0xA5):
                raise ValueError(f"unsupported reset mode: 0x{value:02X}")
        self._transact_write(R.REG_RESET_ROTATE, value)
        if value == 0xA5:
            self._angle_high_written = 0

    def get_angle(self) -> int:
        """读取当前实时旋转角度（低位 + 高位*32768）。"""
        low = self._transact_read(R.REG_ANGLE_FEEDBACK_LOW)
        high = self._transact_read(R.REG_ANGLE_FEEDBACK_HIGH)
        return decode_absolute_angle(low, high)

    def get_set_angle(self) -> int:
        """读取当前设定的绝对旋转角度。"""
        low = self._transact_read(R.REG_ANGLE_LOW)
        high = self._transact_read(R.REG_ANGLE_HIGH)
        return decode_absolute_angle(low, high)

    def get_rotate_init_status(self):
        raw = self._transact_read(R.REG_ROTATE_INIT_STATUS)
        try:
            return R.RotateInitStatus(raw)
        except ValueError:
            return raw

    def get_rotate_status(self):
        raw = self._transact_read(R.REG_ROTATE_STATUS)
        try:
            return R.RotateStatus(raw)
        except ValueError:
            return raw

    def wait_for_rotate(self, timeout: float = 10.0,
                        poll_interval: float = 0.05):
        deadline = time.monotonic() + timeout
        last = None
        stable = 0
        while time.monotonic() < deadline:
            raw = self._transact_read(R.REG_ROTATE_STATUS)
            if raw == R.RotateStatus.MOVING:
                stable = 0
                last = None
            else:
                if raw == last:
                    stable += 1
                else:
                    last = raw
                    stable = 1
                if stable >= 2:
                    try:
                        return R.RotateStatus(raw)
                    except ValueError:
                        return raw
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"rotation not finished within {timeout}s (last status={last})"
        )

    # ---- 参数读写与保存 ----
    def save(self) -> None:
        self._transact_write(R.REG_SAVE, 1)

    def set_auto_init(self, enabled: bool) -> None:
        self._transact_write(R.REG_AUTO_INIT, 1 if enabled else 0)

    def get_auto_init(self) -> int:
        return self._transact_read(R.REG_AUTO_INIT)

    def set_rotate_stall_stop(self, enabled: bool) -> None:
        self._transact_write(R.REG_ROTATE_STALL_STOP, 1 if enabled else 0)

    def get_rotate_stall_stop(self) -> int:
        return self._transact_read(R.REG_ROTATE_STALL_STOP)

    def set_init_direction(self, direction: int) -> None:
        if direction not in (0, 1):
            raise ValueError("init direction must be 0 or 1")
        self._transact_write(R.REG_INIT_DIRECTION, direction)

    def get_init_direction(self) -> int:
        return self._transact_read(R.REG_INIT_DIRECTION)

    def set_device_id(self, new_id: int, save: bool = False) -> None:
        if not 1 <= new_id <= 247:
            raise ValueError(f"device id out of range 1..247: {new_id}")
        self._transact_write(R.REG_DEVICE_ID, new_id)
        self.dev_id = new_id
        if save:
            self.save()

    def get_device_id(self) -> int:
        return self._transact_read(R.REG_DEVICE_ID)

    def set_baudrate(self, baudrate: int) -> None:
        if baudrate not in R.BAUDRATE_CODES:
            raise ValueError(f"unsupported baudrate: {baudrate}")
        self._transact_write(R.REG_BAUDRATE, R.BAUDRATE_CODES[baudrate])

    def get_baudrate(self):
        code = self._transact_read(R.REG_BAUDRATE)
        return R.CODE_TO_BAUDRATE.get(code, code)

    def set_stop_bits(self, stop_bits: int) -> None:
        if stop_bits not in (1, 2):
            raise ValueError("stop bits must be 1 or 2")
        self._transact_write(R.REG_STOP_BITS, 0 if stop_bits == 1 else 1)

    def set_parity(self, parity: str) -> None:
        mapping = {"N": 0, "none": 0, "O": 1, "odd": 1, "E": 2, "even": 2}
        key = parity if parity in ("N", "O", "E") else parity.lower()
        if key not in mapping:
            raise ValueError("parity must be N/O/E")
        self._transact_write(R.REG_PARITY, mapping[key])

    def set_io_mode(self, enabled: bool) -> None:
        self._transact_write(R.REG_IO_MODE, 1 if enabled else 0)


def scan_bus(port: Optional[str] = None, baudrate: int = 115200,
             ids=None, timeout: float = 0.05,
             transport: Optional[Transport] = None, **serial_kwargs):
    """扫描总线上响应的 RGI 从站，返回设备 ID 列表。

    默认逐地址读 0x0200（初始化状态），能正确回帧或返回 Modbus 异常的
    地址都视为在线。
    """
    if ids is None:
        ids = range(1, 248)
    own_transport = transport is None
    if transport is None:
        if not port:
            raise ValueError("必须提供 port 或 transport")
        transport = SerialTransport(
            port, baudrate=baudrate, timeout=timeout, **serial_kwargs
        )
    found = []
    try:
        for dev_id in ids:
            gripper = RGIGripper(dev_id=dev_id, timeout=timeout,
                                 transport=transport)
            try:
                gripper._transact_read(R.REG_INIT_STATUS)
                found.append(dev_id)
            except RGIException:
                found.append(dev_id)
            except (RGITimeoutError, RGIProtocolError):
                continue
    finally:
        if own_transport:
            transport.close()
    return found
