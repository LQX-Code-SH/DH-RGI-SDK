"""内存伪 RGI 从站（Modbus-RTU over fake Transport），用于无硬件测试与 mock 模式。

模拟内容：
- 寄存器读写（支持 0x03 连续读、0x06 写单个寄存器）
- 初始化（0x0100）状态 2 -> 1 延时转换
- 位置运动（0x0103）状态 0(MOVING) -> 1(ARRIVED) 或 2(GRIPPED)
- 绝对/相对旋转（0x0105/0x0109）到位与角度更新
- 停止旋转（0x0502）与复位（0x0506）
"""
from __future__ import annotations

import threading
import time

from rgi_sdk import registers as R
from rgi_sdk.protocol import (
    append_crc,
    check_crc,
    decode_absolute_angle,
    u16_to_s16,
)
from rgi_sdk.transport import Transport


class MockRgiTransport(Transport):
    def __init__(self, dev_id: int = 1, motion_duration: float = 0.05,
                 init_duration: float = 0.05, object_present: bool = False,
                 object_permille: int = 400):
        self.dev_id = dev_id
        self.motion_duration = float(motion_duration)
        self.init_duration = float(init_duration)
        self.object_present = bool(object_present)
        self.object_permille = int(object_permille)
        # 故障注入：夹持结束时报告 DROPPED(3)；旋转结束时报告 STALLED(2)
        self.simulate_drop = False
        self.simulate_stall = False
        # 故障注入：指定 (function, exception_code) 时该功能码返回 Modbus 异常帧
        self.force_exception = None

        self.registers = {
            R.REG_INIT_STATUS: 0,
            R.REG_GRIP_STATUS: 1,
            R.REG_POSITION_FEEDBACK: 1000,
            R.REG_ERROR_FEEDBACK: 0,
            R.REG_ANGLE_FEEDBACK_LOW: 0,
            R.REG_ANGLE_FEEDBACK_HIGH: 0,
            R.REG_ROTATE_INIT_STATUS: 0,
            R.REG_ROTATE_STATUS: 1,
            R.REG_FORCE: 50,
            R.REG_SPEED: 50,
            R.REG_POSITION: 1000,
            R.REG_ROTATE_SPEED: 30,
            R.REG_ROTATE_FORCE: 30,
            R.REG_ANGLE_LOW: 0,
            R.REG_ANGLE_HIGH: 0,
            R.REG_RELATIVE_ANGLE: 0,
            R.REG_AUTO_INIT: 0,
            R.REG_ROTATE_STALL_STOP: 0,
            R.REG_DEVICE_ID: dev_id,
            R.REG_BAUDRATE: 0,
            R.REG_PARITY: 0,
            R.REG_STOP_BITS: 0,
            R.REG_INIT_DIRECTION: 0,
        }
        self._angle = 0
        self._rx = bytearray()
        self._lock = threading.RLock()
        self._pending = {}
        self._init_need = (False, False)
        self._target_position = None
        self._target_angle = None
        self.silent = False
        self.closed = False
        self.frames = []
        self.saved = False

    # ---- 内部模拟 ----
    def _set_angle(self, angle: int) -> None:
        self._angle = int(angle)
        # 反馈寄存器使用低位 + 高位*32768 编码
        high_val = angle // 32768 if angle >= 0 else -((-angle - 1) // 32768)
        low_val = angle - high_val * 32768
        self.registers[R.REG_ANGLE_FEEDBACK_LOW] = low_val & 0xFFFF
        self.registers[R.REG_ANGLE_FEEDBACK_HIGH] = high_val & 0xFFFF
        self.registers[R.REG_ANGLE_LOW] = low_val & 0xFFFF
        self.registers[R.REG_ANGLE_HIGH] = high_val & 0xFFFF

    def _tick(self) -> None:
        now = time.monotonic()
        if "init" in self._pending and now >= self._pending["init"]:
            need_grip, need_rot = self._init_need
            if need_grip:
                self.registers[R.REG_INIT_STATUS] = 1
            if need_rot:
                self.registers[R.REG_ROTATE_INIT_STATUS] = 1
                self._set_angle(0)
            self._pending.pop("init", None)
        if "move" in self._pending and now >= self._pending["move"]:
            target = int(self._target_position if self._target_position is not None else 0)
            if self.simulate_drop:
                self.registers[R.REG_POSITION_FEEDBACK] = target
                self.registers[R.REG_GRIP_STATUS] = 3  # DROPPED
            elif self.object_present and target <= self.object_permille:
                self.registers[R.REG_POSITION_FEEDBACK] = self.object_permille
                self.registers[R.REG_GRIP_STATUS] = 2  # GRIPPED
            else:
                self.registers[R.REG_POSITION_FEEDBACK] = target
                self.registers[R.REG_GRIP_STATUS] = 1  # ARRIVED
            self._pending.pop("move", None)
        if "rotate" in self._pending and now >= self._pending["rotate"]:
            target = int(self._target_angle if self._target_angle is not None else self._angle)
            if self.simulate_stall:
                self.registers[R.REG_ROTATE_STATUS] = 2  # STALLED
            else:
                self._set_angle(target)
                self.registers[R.REG_ROTATE_STATUS] = 1
            self.registers[R.REG_RELATIVE_ANGLE] = 0
            self._pending.pop("rotate", None)

    def _apply_write(self, reg: int, val: int) -> None:
        now = time.monotonic()
        self.registers[reg] = val
        if reg == R.REG_INIT:
            mode = val
            need_grip = mode in (0x01, 0x02, 0xA5)
            need_rot = mode in (0x01, 0x03, 0x0A, 0xA5)
            self._init_need = (need_grip, need_rot)
            if need_grip:
                self.registers[R.REG_INIT_STATUS] = 2
            if need_rot:
                self.registers[R.REG_ROTATE_INIT_STATUS] = 2
            if need_grip or need_rot:
                self._pending["init"] = now + self.init_duration
        elif reg == R.REG_POSITION:
            self._target_position = int(val)
            self.registers[R.REG_GRIP_STATUS] = 0  # MOVING
            self._pending["move"] = now + self.motion_duration
        elif reg == R.REG_ANGLE_LOW:
            low = val
            high = self.registers.get(R.REG_ANGLE_HIGH, 0)
            self._target_angle = decode_absolute_angle(low, high)
            self.registers[R.REG_ROTATE_STATUS] = 0  # MOVING
            self._pending["rotate"] = now + self.motion_duration
        elif reg == R.REG_RELATIVE_ANGLE:
            delta = u16_to_s16(val)
            self._target_angle = self._angle + delta
            self.registers[R.REG_ROTATE_STATUS] = 0
            self._pending["rotate"] = now + self.motion_duration
        elif reg == R.REG_ROTATE_STOP:
            if val:
                self._pending.pop("rotate", None)
                self.registers[R.REG_ROTATE_STATUS] = 1
        elif reg == R.REG_RESET_ROTATE:
            if val == 0x01:
                # 软件复位：累计角度折算到 ±360° 内，不运动
                self._set_angle(((self._angle + 180) % 360) - 180)
            elif val == 0xA5:
                self._pending.pop("rotate", None)
                self._set_angle(0)
                self.registers[R.REG_ROTATE_STATUS] = 1
        elif reg == R.REG_SAVE:
            self.saved = True

    # ---- Transport 接口 ----
    def write(self, data: bytes) -> None:
        with self._lock:
            self.frames.append(bytes(data))
            self._tick()
            if self.silent:
                return
            if not check_crc(data) or len(data) < 8:
                return
            dev, func = data[0], data[1]
            if dev != self.dev_id:
                return
            if self.force_exception is not None:
                ex_func, ex_code = self.force_exception
                if func == ex_func:
                    self._rx.extend(append_crc(bytes(
                        (dev, func | 0x80, int(ex_code) & 0xFF)
                    )))
                    return
            if func == 0x06:
                reg = (data[2] << 8) | data[3]
                val = (data[4] << 8) | data[5]
                self._apply_write(reg, val)
                self._rx.extend(bytes(data))
            elif func == 0x03:
                reg = (data[2] << 8) | data[3]
                count = (data[4] << 8) | data[5]
                if not 1 <= count <= 125:
                    return
                payload = bytearray((dev, 0x03, 2 * count))
                for i in range(count):
                    value = int(self.registers.get(reg + i, 0)) & 0xFFFF
                    payload.extend(((value >> 8) & 0xFF, value & 0xFF))
                self._rx.extend(append_crc(bytes(payload)))

    def read(self, size: int) -> bytes:
        with self._lock:
            chunk = bytes(self._rx[:size])
            del self._rx[:size]
            return chunk

    def reset_input_buffer(self) -> None:
        with self._lock:
            self._rx.clear()

    def close(self) -> None:
        # 保留寄存器状态，便于断线重连测试复用同一 mock 实例
        self.closed = True
