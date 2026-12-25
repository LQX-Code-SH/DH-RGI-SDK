"""线程安全的 RGI 驱动封装：面向 ROS 2 节点的串口生命周期、状态快照与动作控制。"""
from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Callable, Optional, Tuple

from rgi_sdk import RGIGripper
from rgi_sdk import registers as R
from rgi_sdk.protocol import (
    RGITimeoutError,
    decode_absolute_angle,
    encode_absolute_angle,
)


class RgiDriverError(Exception):
    """驱动层错误基类。"""


class RgiValidationError(RgiDriverError):
    """命令参数不合法。"""


class RgiCancelled(RgiDriverError):
    """动作被取消。"""


def parse_parity(value) -> str:
    key = str(value).strip().lower()
    mapping = {
        "none": "N", "n": "N",
        "odd": "O", "o": "O",
        "even": "E", "e": "E",
    }
    if key not in mapping:
        raise ValueError(f"parity must be none/odd/even or N/O/E: {value}")
    return mapping[key]


def resolve_force_pct(value: int, default: int) -> int:
    pct = int(value)
    if pct == 0:
        pct = int(default)
    if not 20 <= pct <= 100:
        raise RgiValidationError(f"force_pct out of range 20..100: {value}")
    return pct


def resolve_speed_pct(value: int, default: int) -> int:
    pct = int(value)
    if pct == 0:
        pct = int(default)
    if not 1 <= pct <= 100:
        raise RgiValidationError(f"speed_pct out of range 1..100: {value}")
    return pct


def validate_position_permille(permille: int) -> int:
    try:
        value = int(permille)
    except (TypeError, ValueError) as exc:
        raise RgiValidationError(f"invalid position_permille: {permille}") from exc
    if not 0 <= value <= 1000:
        raise RgiValidationError(
            f"position_permille out of range 0..1000: {permille}"
        )
    return value


def validate_rotate_target(angle_mode: int, angle_deg: int) -> Tuple[int, int]:
    try:
        mode = int(angle_mode)
        angle = int(angle_deg)
    except (TypeError, ValueError) as exc:
        raise RgiValidationError("invalid rotation target") from exc
    if mode not in (0, 1):
        raise RgiValidationError(f"angle_mode must be 0(abs) or 1(rel): {angle_mode}")
    if mode == 0:
        try:
            encode_absolute_angle(angle)
        except (ValueError, TypeError) as exc:
            raise RgiValidationError(
                f"absolute angle out of range (-5275648..5275647): {angle}"
            ) from exc
    else:
        if not -32768 <= angle <= 32767:
            raise RgiValidationError(
                f"relative angle out of range -32768..32767: {angle}"
            )
    return mode, angle


@dataclass
class RgiSnapshot:
    init_state: int = 0
    grip_state: int = 0
    position_permille: int = 0
    error_code: int = 0
    angle_deg: int = 0
    rotate_init_state: int = 0
    rotate_state: int = 0


def _as_int(value) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return int(getattr(value, "value", 0))


class RgiDriver:
    """包装 rgi_sdk.RGIGripper，提供连接管理、状态快照、等待/取消与参数校验。"""

    def __init__(self, port: str = "/dev/ttyUSB0", dev_id: int = 1,
                 baudrate: int = 115200, parity="none", stop_bits: int = 1,
                 timeout: float = 0.2, retries: int = 2, transport=None):
        self.port = port
        self.dev_id = int(dev_id)
        if not 1 <= self.dev_id <= 247:
            raise ValueError(f"dev_id must be in 1..247: {dev_id}")
        self.baudrate = int(baudrate)
        if self.baudrate <= 0:
            raise ValueError(f"baudrate must be > 0: {baudrate}")
        self.parity = parse_parity(parity)
        self.stop_bits = int(stop_bits)
        if self.stop_bits not in (1, 2):
            raise ValueError(f"stop_bits must be 1 or 2: {stop_bits}")
        self.timeout = float(timeout)
        if not self.timeout > 0:
            raise ValueError(f"timeout must be > 0: {timeout}")
        self.retries = int(retries)
        if self.retries < 0:
            raise ValueError(f"retries must be >= 0: {retries}")
        self._fixed_transport = transport
        self._gripper: Optional[RGIGripper] = None
        self._lock = threading.RLock()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._gripper is not None

    def try_connect(self) -> None:
        """连接串口/构造 RGIGripper；失败时抛出原始异常。"""
        with self._lock:
            if self._gripper is not None:
                return
            if self._fixed_transport is not None:
                self._gripper = RGIGripper(
                    dev_id=self.dev_id,
                    timeout=self.timeout,
                    retries=self.retries,
                    transport=self._fixed_transport,
                )
            else:
                self._gripper = RGIGripper(
                    port=self.port,
                    dev_id=self.dev_id,
                    baudrate=self.baudrate,
                    timeout=self.timeout,
                    retries=self.retries,
                    parity=self.parity,
                    stopbits=self.stop_bits,
                )

    def close(self) -> None:
        with self._lock:
            gripper = self._gripper
            self._gripper = None
        if gripper is not None:
            try:
                gripper.disconnect()
            except Exception:
                pass

    def _get_gripper(self) -> RGIGripper:
        with self._lock:
            gripper = self._gripper
        if gripper is None:
            raise RgiDriverError("gripper not connected")
        return gripper

    # ---- 状态 ----
    def read_snapshot(self) -> RgiSnapshot:
        gripper = self._get_gripper()
        # 批量读：0x0200..0x0202（初始化/夹持/位置），0x0205（错误），
        # 0x0208..0x020B（角度低/高、旋转初始化、旋转状态）
        a = gripper.read_registers(R.REG_INIT_STATUS, 3)
        error_code = gripper.read_register(R.REG_ERROR_FEEDBACK)
        b = gripper.read_registers(R.REG_ANGLE_FEEDBACK_LOW, 4)
        return RgiSnapshot(
            init_state=_as_int(a[0]),
            grip_state=_as_int(a[1]),
            position_permille=_as_int(a[2]),
            error_code=_as_int(error_code),
            angle_deg=decode_absolute_angle(b[0], b[1]),
            rotate_init_state=_as_int(b[2]),
            rotate_state=_as_int(b[3]),
        )

    # ---- 初始化 ----
    def initialize(self, mode: int = 1, wait: bool = False,
                   timeout: float = 10.0, poll_interval: float = 0.05):
        mode = int(mode)
        if mode == 0:
            mode = 1
        if mode not in (1, 2, 3, 10, 0xA5):
            raise RgiValidationError(f"unsupported init mode: {mode}")
        gripper = self._get_gripper()
        gripper.initialize(mode)
        need_grip = mode in (1, 2, 0xA5)
        need_rot = mode in (1, 3, 0x0A, 0xA5)
        if wait:
            self._wait_init(need_grip, need_rot, timeout, poll_interval)
            if mode == 0xA5:
                gripper.save()

    def _wait_init(self, need_grip: bool, need_rot: bool,
                   timeout: float, poll_interval: float) -> None:
        gripper = self._get_gripper()
        time.sleep(min(0.02, poll_interval))
        deadline = time.monotonic() + timeout
        last_grip = last_rot = None
        while time.monotonic() < deadline:
            last_grip = _as_int(gripper.get_init_status())
            last_rot = _as_int(gripper.get_rotate_init_status())
            if (not need_grip or last_grip == 1) and (
                not need_rot or last_rot == 1
            ):
                return
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"initialization not finished within {timeout}s "
            f"(init={last_grip}, rotate_init={last_rot})"
        )

    def recalibrate(self, wait: bool = True, timeout: float = 10.0,
                    poll_interval: float = 0.05):
        self.initialize(0xA5, wait=wait, timeout=timeout,
                        poll_interval=poll_interval)

    # ---- 夹持 ----
    def start_move(self, permille: int, force_pct: int, speed_pct: int) -> None:
        value = validate_position_permille(permille)
        if not 20 <= int(force_pct) <= 100:
            raise RgiValidationError(f"force_pct out of range 20..100: {force_pct}")
        if not 1 <= int(speed_pct) <= 100:
            raise RgiValidationError(f"speed_pct out of range 1..100: {speed_pct}")
        self._get_gripper().move(
            value, force=int(force_pct), speed=int(speed_pct), wait=False
        )

    def wait_for_move(self, timeout: float = 30.0, poll_interval: float = 0.05,
                      cancel_check: Optional[Callable[[], bool]] = None,
                      on_feedback: Optional[Callable[[int, int], None]] = None
                      ) -> Tuple[int, int]:
        """等待夹持到位，返回 (grip_state, position_permille)。

        连续两次相同非运动状态确认；DROPPED(3) 立即返回。
        cancel_check 返回 True 时抛 RgiCancelled（夹持无停止寄存器，运动继续）。
        """
        gripper = self._get_gripper()
        deadline = time.monotonic() + timeout
        last = None
        stable = 0
        last_pos = 0
        while time.monotonic() < deadline:
            if cancel_check is not None and cancel_check():
                raise RgiCancelled(
                    "move action canceled (RGI has no grip stop register; motion continues)"
                )
            values = gripper.read_registers(R.REG_GRIP_STATUS, 2)
            raw, last_pos = _as_int(values[0]), _as_int(values[1])
            if on_feedback is not None:
                on_feedback(last_pos, raw)
            if raw == 0:  # MOVING
                stable = 0
                last = None
            elif raw == 3:  # DROPPED
                return raw, last_pos
            else:
                if raw == last:
                    stable += 1
                else:
                    last = raw
                    stable = 1
                if stable >= 2:
                    return raw, last_pos
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"gripper move not finished within {timeout}s "
            f"(last_status={last}, position={last_pos})"
        )

    # ---- 旋转 ----
    def start_rotate(self, angle_mode: int, angle_deg: int,
                     force_pct: int, speed_pct: int) -> None:
        mode, angle = validate_rotate_target(angle_mode, angle_deg)
        if not 20 <= int(force_pct) <= 100:
            raise RgiValidationError(
                f"rotate_force_pct out of range 20..100: {force_pct}"
            )
        if not 1 <= int(speed_pct) <= 100:
            raise RgiValidationError(
                f"rotate_speed_pct out of range 1..100: {speed_pct}"
            )
        gripper = self._get_gripper()
        if mode == 0:
            gripper.rotate_to(
                angle, speed=int(speed_pct), force=int(force_pct), wait=False
            )
        else:
            gripper.rotate_relative(
                angle, speed=int(speed_pct), force=int(force_pct), wait=False
            )

    def wait_for_rotate(self, timeout: float = 30.0, poll_interval: float = 0.05,
                        cancel_check: Optional[Callable[[], bool]] = None,
                        on_feedback: Optional[Callable[[int, int], None]] = None
                        ) -> Tuple[int, int]:
        """等待旋转到位，返回 (rotate_state, angle_deg)。

        cancel_check 触发时先发旋转停止（0x0502=1）再抛 RgiCancelled。
        """
        gripper = self._get_gripper()
        deadline = time.monotonic() + timeout
        last = None
        stable = 0
        last_angle = 0
        while time.monotonic() < deadline:
            if cancel_check is not None and cancel_check():
                try:
                    gripper.rotate_stop()
                except Exception:
                    pass
                raise RgiCancelled("rotate action canceled; stop command sent")
            values = gripper.read_registers(R.REG_ANGLE_FEEDBACK_LOW, 4)
            last_angle = decode_absolute_angle(values[0], values[1])
            raw = _as_int(values[3])
            if on_feedback is not None:
                on_feedback(last_angle, raw)
            if raw == 0:  # MOVING
                stable = 0
                last = None
            else:
                if raw == last:
                    stable += 1
                else:
                    last = raw
                    stable = 1
                if stable >= 2:
                    return raw, last_angle
            time.sleep(poll_interval)
        raise RGITimeoutError(
            f"rotation not finished within {timeout}s "
            f"(last_status={last}, angle={last_angle})"
        )

    def stop_rotate(self) -> int:
        gripper = self._get_gripper()
        gripper.rotate_stop()
        return _as_int(gripper.get_rotate_status())

    def reset_rotate(self, mode: int) -> None:
        mode = int(mode)
        if mode not in (1, 2):
            raise RgiValidationError(f"reset mode must be 1(multi_turn) or 2(home): {mode}")
        self._get_gripper().reset_rotate("multi_turn" if mode == 1 else "home")

    # ---- 配置 ----
    def save(self) -> None:
        self._get_gripper().save()
