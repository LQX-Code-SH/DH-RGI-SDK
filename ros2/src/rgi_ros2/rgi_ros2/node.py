"""RGI 夹爪 ROS 2 驱动节点（rclpy）。

接口（相对节点命名空间，默认 /rgi）：
  话题   state / cmd
  服务   get_state, initialize, move, rotate, stop_rotate, reset_rotate,
         save, recalibrate
  动作   move, rotate
  诊断   /diagnostics
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from rgi_interfaces.msg import GripStatus, GripCmd
from rgi_interfaces.srv import (
    GetState,
    Initialize,
    Move,
    Rotate,
    StopRotate,
    ResetRotate,
    Save,
    Recalibrate,
)
from rgi_interfaces.action import Move as MoveAction
from rgi_interfaces.action import Rotate as RotateAction
from .driver import (
    RgiCancelled,
    RgiDriver,
    RgiDriverError,
    parse_parity,
    resolve_force_pct,
    resolve_speed_pct,
    validate_position_permille,
    validate_rotate_target,
)
from .mock import MockRgiTransport


class RgiNode(Node):
    def __init__(self):
        super().__init__("rgi_node")

        # ---- 参数 ----
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("dev_id", 1)
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("parity", "none")
        self.declare_parameter("stop_bits", 1)
        self.declare_parameter("timeout", 0.2)
        self.declare_parameter("retries", 2)
        self.declare_parameter("poll_rate_hz", 10.0)
        self.declare_parameter("stroke_m", 0.0)
        self.declare_parameter("frame_id", "rgi")
        self.declare_parameter("auto_initialize_on_start", False)
        self.declare_parameter("default_force_pct", 50)
        self.declare_parameter("default_speed_pct", 50)
        self.declare_parameter("default_rotate_force_pct", 30)
        self.declare_parameter("default_rotate_speed_pct", 30)
        self.declare_parameter("motion_timeout_s", 30.0)
        self.declare_parameter("rotate_timeout_s", 30.0)
        self.declare_parameter("init_timeout_s", 10.0)
        self.declare_parameter("cmd_timeout_s", 0.0)
        self.declare_parameter("reconnect_interval_s", 1.0)
        self.declare_parameter("allow_recalibrate", False)
        self.declare_parameter("mock", False)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self._port = str(gp("port"))
        self._dev_id = int(gp("dev_id"))
        self._baudrate = int(gp("baudrate"))
        self._parity = str(gp("parity"))
        self._stop_bits = int(gp("stop_bits"))
        self._serial_timeout = float(gp("timeout"))
        self._retries = int(gp("retries"))
        self._poll_rate_hz = float(gp("poll_rate_hz"))
        self._stroke_m = float(gp("stroke_m"))
        self._frame_id = str(gp("frame_id"))
        self._auto_init = bool(gp("auto_initialize_on_start"))
        self._default_force = int(gp("default_force_pct"))
        self._default_speed = int(gp("default_speed_pct"))
        self._default_rotate_force = int(gp("default_rotate_force_pct"))
        self._default_rotate_speed = int(gp("default_rotate_speed_pct"))
        self._motion_timeout = float(gp("motion_timeout_s"))
        self._rotate_timeout = float(gp("rotate_timeout_s"))
        self._init_timeout = float(gp("init_timeout_s"))
        self._cmd_timeout = float(gp("cmd_timeout_s"))
        self._reconnect_interval = max(0.1, float(gp("reconnect_interval_s")))
        self._allow_recalibrate = bool(gp("allow_recalibrate"))
        self._mock = bool(gp("mock"))

        # 基础参数校验
        if self._poll_rate_hz <= 0:
            raise ValueError("poll_rate_hz must be > 0")
        if not 1 <= self._dev_id <= 247:
            raise ValueError(f"dev_id must be in 1..247: {self._dev_id}")
        if self._baudrate <= 0:
            raise ValueError(f"baudrate must be > 0: {self._baudrate}")
        if not self._serial_timeout > 0:
            raise ValueError(f"timeout must be > 0: {self._serial_timeout}")
        if self._retries < 0:
            raise ValueError(f"retries must be >= 0: {self._retries}")
        if self._stroke_m < 0:
            raise ValueError("stroke_m must be >= 0")
        for name, value in (
            ("default_force_pct", self._default_force),
            ("default_rotate_force_pct", self._default_rotate_force),
        ):
            if not 20 <= value <= 100:
                raise ValueError(f"{name} out of range 20..100: {value}")
        for name, value in (
            ("default_speed_pct", self._default_speed),
            ("default_rotate_speed_pct", self._default_rotate_speed),
        ):
            if not 1 <= value <= 100:
                raise ValueError(f"{name} out of range 1..100: {value}")
        parse_parity(self._parity)
        self._poll_interval = max(0.02, 1.0 / self._poll_rate_hz)

        # ---- 并发控制 ----
        self._cmd_lock = threading.Lock()       # 命令互斥（动作/服务/cmd 话题）
        self._cmd_msg_lock = threading.Lock()   # cmd 话题回调内部状态
        self._cb_group = ReentrantCallbackGroup()
        self._timer_group = MutuallyExclusiveCallbackGroup()

        # ---- 状态缓存 ----
        self._last_snapshot = None
        self._last_snapshot_time = 0.0
        self._poll_failures = 0
        self._last_reconnect_attempt = -1e9
        self._last_poll_error = None
        self._auto_init_sent_at = None
        self._auto_init_done = False
        self._last_cmd_time = None
        self._prev_cmd_flags = (0, 0, 0, 0)
        self._pending_init = False
        self._pending_reset = 0
        self._last_grip_target = None
        self._last_rotate_target = None

        # ---- 通信 ----
        if self._mock:
            transport = MockRgiTransport(dev_id=self._dev_id)
            self._driver = RgiDriver(
                port=self._port, dev_id=self._dev_id, baudrate=self._baudrate,
                parity=self._parity, stop_bits=self._stop_bits,
                timeout=self._serial_timeout, retries=self._retries,
                transport=transport,
            )
            self.get_logger().warn("mock mode enabled: using in-memory fake RGI slave")
        else:
            self._driver = RgiDriver(
                port=self._port, dev_id=self._dev_id, baudrate=self._baudrate,
                parity=self._parity, stop_bits=self._stop_bits,
                timeout=self._serial_timeout, retries=self._retries,
            )

        # ---- ROS 接口 ----
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._state_pub = self.create_publisher(GripStatus, "state", qos)
        self._diag_pub = self.create_publisher(
            DiagnosticArray, "/diagnostics", 10
        )
        self.create_subscription(
            GripCmd, "cmd", self._on_cmd, qos, callback_group=self._cb_group
        )

        self.create_service(
            GetState, "get_state", self._srv_get_state,
            callback_group=self._cb_group,
        )
        self.create_service(
            Initialize, "initialize", self._srv_initialize,
            callback_group=self._cb_group,
        )
        self.create_service(
            Move, "move", self._srv_move, callback_group=self._cb_group
        )
        self.create_service(
            Rotate, "rotate", self._srv_rotate, callback_group=self._cb_group
        )
        self.create_service(
            StopRotate, "stop_rotate", self._srv_stop_rotate,
            callback_group=self._cb_group,
        )
        self.create_service(
            ResetRotate, "reset_rotate", self._srv_reset_rotate,
            callback_group=self._cb_group,
        )
        self.create_service(
            Save, "save", self._srv_save, callback_group=self._cb_group
        )
        self.create_service(
            Recalibrate, "recalibrate", self._srv_recalibrate,
            callback_group=self._cb_group,
        )

        self._move_action = ActionServer(
            self, MoveAction, "move",
            execute_callback=self._execute_move,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self._rotate_action = ActionServer(
            self, RotateAction, "rotate",
            execute_callback=self._execute_rotate,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self.create_timer(
            self._poll_interval, self._poll, callback_group=self._timer_group
        )
        self.create_timer(
            1.0, self._publish_diagnostics, callback_group=self._timer_group
        )

        # 首次连接（失败不致命，交给轮询定时器重连）
        self._try_reconnect(time.monotonic())
        self.get_logger().info(
            f"RGI node ready: port={self._port} dev_id={self._dev_id} "
            f"stroke_m={self._stroke_m} mock={self._mock}"
        )

    # ------------------------------------------------------------------
    # 连接与轮询
    # ------------------------------------------------------------------
    def _try_reconnect(self, now: float) -> None:
        if now - self._last_reconnect_attempt < self._reconnect_interval:
            return
        self._last_reconnect_attempt = now
        if self._driver.connected:
            return
        try:
            self._driver.try_connect()
            self._poll_failures = 0
            self._last_poll_error = None
            self._auto_init_sent_at = None
            self._auto_init_done = False
            self.get_logger().info(
                f"connected to RGI: port={self._port} dev_id={self._dev_id}"
            )
        except Exception as exc:  # 串口不存在/权限/总线错误
            self.get_logger().error(
                f"connect failed: {exc}",
                throttle_duration_sec=max(1.0, self._reconnect_interval),
            )

    def _start_auto_init(self, now: float) -> None:
        if not self._cmd_lock.acquire(blocking=False):
            return
        try:
            self._driver.initialize(1, wait=False)
            self.get_logger().info("auto initialization started")
        except Exception as exc:
            self.get_logger().warn(f"auto initialization failed: {exc}")
        finally:
            # 无论成败都记录尝试时间，失败/超时后按 init_timeout_s 重试
            self._auto_init_sent_at = now
            self._release_cmd_lock()

    def _poll(self) -> None:
        now = time.monotonic()
        if not self._driver.connected:
            self._try_reconnect(now)
            return
        try:
            snapshot = self._driver.read_snapshot()
        except Exception as exc:
            self._poll_failures += 1
            self._last_poll_error = str(exc)
            self.get_logger().warn(
                f"state poll failed ({self._poll_failures}): {exc}",
                throttle_duration_sec=1.0,
            )
            if self._poll_failures >= 3:
                self.get_logger().error(
                    "communication failed repeatedly; closing port for reconnect"
                )
                self._driver.close()
                self._poll_failures = 0
                self._auto_init_sent_at = None
                self._auto_init_done = False
                self._last_reconnect_attempt = now
            return
        self._poll_failures = 0
        self._last_poll_error = None
        self._last_snapshot = snapshot
        self._last_snapshot_time = time.monotonic()
        self._state_pub.publish(self._make_status_msg(snapshot))

        # 可选：启动/重连后自动初始化（超时或失败后重新发送）
        if self._auto_init and not self._auto_init_done:
            if snapshot.init_state == 1 and snapshot.rotate_init_state == 1:
                self._auto_init_done = True
                if self._auto_init_sent_at is not None:
                    self.get_logger().info("auto initialization completed")
            elif self._auto_init_sent_at is None:
                self._start_auto_init(now)
            elif now - self._auto_init_sent_at > self._init_timeout:
                self.get_logger().warn(
                    "auto initialization timed out; retrying"
                )
                self._start_auto_init(now)

        # 可选：cmd 话题断流保护（仅停止旋转）
        if (
            self._cmd_timeout > 0.0
            and self._last_cmd_time is not None
            and snapshot.rotate_state == 0
            and time.monotonic() - self._last_cmd_time > self._cmd_timeout
        ):
            if self._cmd_lock.acquire(blocking=False):
                self._last_cmd_time = None
                try:
                    self._driver.stop_rotate()
                    self.get_logger().warn(
                        "cmd topic timeout: sent rotate stop"
                    )
                except Exception as exc:
                    self.get_logger().warn(f"cmd timeout rotate stop failed: {exc}")
                finally:
                    self._cmd_lock.release()

    def _make_status_msg(self, snapshot) -> GripStatus:
        msg = GripStatus()
        msg.header = Header(
            stamp=self.get_clock().now().to_msg(), frame_id=self._frame_id
        )
        msg.init_state = int(snapshot.init_state)
        msg.grip_state = int(snapshot.grip_state)
        msg.error_code = int(snapshot.error_code)
        msg.homed = 1 if int(snapshot.init_state) == 1 else 0
        msg.rotate_init_state = int(snapshot.rotate_init_state)
        msg.rotate_state = int(snapshot.rotate_state)
        msg.position_permille = int(snapshot.position_permille)
        msg.angle_deg = int(snapshot.angle_deg)
        if self._stroke_m > 0.0:
            msg.pos = float(snapshot.position_permille) / 1000.0 * self._stroke_m
        else:
            msg.pos = float("nan")
        msg.vel = float("nan")
        msg.cur = float("nan")
        return msg

    def _publish_diagnostics(self) -> None:
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus()
        node_name = self.get_fully_qualified_name().strip("/").replace("/", ".")
        status.name = f"rgi:{self._dev_id}:{node_name}"
        status.hardware_id = f"rgi_{self._dev_id}"
        snap = self._last_snapshot
        connected = self._driver.connected
        if not connected:
            status.level = DiagnosticStatus.ERROR
            if self._last_poll_error:
                status.message = (
                    f"communication error (reconnecting): {self._last_poll_error}"
                )
            else:
                status.message = "disconnected"
        elif self._poll_failures > 0:
            status.level = DiagnosticStatus.WARN
            status.message = (
                f"intermittent poll failures: {self._poll_failures} "
                f"({self._last_poll_error})"
            )
        elif snap is None:
            status.level = DiagnosticStatus.WARN
            status.message = "waiting for first state"
        elif int(snap.error_code) != 0:
            status.level = DiagnosticStatus.ERROR
            status.message = f"device error_code={snap.error_code}"
        elif int(snap.init_state) != 1:
            status.level = DiagnosticStatus.WARN
            status.message = "not initialized"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "ok"
        pairs = {
            "connected": str(connected),
            "port": self._port,
            "dev_id": str(self._dev_id),
            "init_state": str(snap.init_state if snap else ""),
            "grip_state": str(snap.grip_state if snap else ""),
            "rotate_init_state": str(snap.rotate_init_state if snap else ""),
            "rotate_state": str(snap.rotate_state if snap else ""),
            "error_code": str(snap.error_code if snap else ""),
            "position_permille": str(snap.position_permille if snap else ""),
            "angle_deg": str(snap.angle_deg if snap else ""),
            "poll_failures": str(self._poll_failures),
            "last_poll_error": str(self._last_poll_error or ""),
        }
        status.values = [
            KeyValue(key=k, value=v) for k, v in pairs.items()
        ]
        arr.status.append(status)
        self._diag_pub.publish(arr)

    # ------------------------------------------------------------------
    # 通用助手
    # ------------------------------------------------------------------
    def _check_initialized_locked(self, need_rotate: bool) -> None:
        """调用方必须持有 _cmd_lock。检查初始化状态，不满足抛 RgiDriverError。"""
        snap = self._last_snapshot
        if snap is None or (time.monotonic() - self._last_snapshot_time) > 1.0:
            try:
                snap = self._driver.read_snapshot()
            except Exception as exc:
                raise RgiDriverError(f"cannot read gripper state: {exc}") from exc
            self._last_snapshot = snap
            self._last_snapshot_time = time.monotonic()
        if need_rotate:
            if int(snap.rotate_init_state) != 1:
                raise RgiDriverError(
                    "rotation not initialized; call initialize first"
                )
        elif int(snap.init_state) != 1:
            raise RgiDriverError("gripper not initialized; call initialize first")

    def _read_snapshot_safe(self):
        try:
            snap = self._driver.read_snapshot()
            self._last_snapshot = snap
            self._last_snapshot_time = time.monotonic()
            return snap
        except Exception:
            return self._last_snapshot

    def _release_cmd_lock(self) -> None:
        try:
            self._cmd_lock.release()
        except RuntimeError:
            pass

    # ------------------------------------------------------------------
    # cmd 话题
    # ------------------------------------------------------------------
    def _on_cmd(self, msg: GripCmd) -> None:
        with self._cmd_msg_lock:
            self._on_cmd_locked(msg)

    def _on_cmd_locked(self, msg: GripCmd) -> None:
        self._last_cmd_time = time.monotonic()
        if int(msg.mode) != 0:
            self.get_logger().warn(
                f"unsupported GripCmd mode={msg.mode}; only 0 is supported",
                throttle_duration_sec=5.0,
            )

        cur_init = int(msg.init)
        cur_homing = int(msg.homing)
        cur_stop = int(msg.stop)
        cur_reset = int(msg.reset)
        p_init, p_homing, p_stop, p_reset = self._prev_cmd_flags
        init_edge = p_init == 0 and cur_init != 0
        homing_edge = p_homing == 0 and cur_homing != 0
        stop_edge = p_stop == 0 and cur_stop != 0
        reset_cmd = (
            cur_reset if cur_reset in (1, 2) and cur_reset != p_reset else 0
        )
        self._prev_cmd_flags = (cur_init, cur_homing, cur_stop, cur_reset)

        # 停止旋转不依赖 _cmd_lock：正在执行的动作/长服务持有该锁时也能立即停止
        if stop_edge:
            try:
                self._driver.stop_rotate()
                self.get_logger().info("GripCmd: rotate stop sent")
            except Exception as exc:
                self.get_logger().error(f"GripCmd stop failed: {exc}")

        # init/homing/reset 若遇命令锁占用则挂起，后续 cmd 消息重试直至执行
        if init_edge or homing_edge:
            self._pending_init = True
        if reset_cmd:
            self._pending_reset = reset_cmd

        # 解析目标位置（pos 为 NaN 表示不改变夹持目标）
        grip_target = None
        pos_m = float(msg.pos)
        if not math.isnan(pos_m):
            if self._stroke_m <= 0.0:
                if pos_m != 0.0:
                    self.get_logger().warn(
                        "GripCmd pos received but stroke_m is not configured; "
                        "ignoring gripper position command",
                        throttle_duration_sec=5.0,
                    )
            elif not math.isfinite(pos_m) or pos_m < -1e-9 or pos_m > self._stroke_m + 1e-9:
                self.get_logger().error(
                    f"GripCmd pos={pos_m} out of range 0..{self._stroke_m}; "
                    "ignoring gripper position command",
                    throttle_duration_sec=2.0,
                )
            else:
                try:
                    permille = int(round(
                        max(0.0, min(self._stroke_m, pos_m))
                        / self._stroke_m * 1000.0
                    ))
                    force = resolve_force_pct(int(msg.force_pct), self._default_force)
                    speed = resolve_speed_pct(int(msg.speed_pct), self._default_speed)
                    grip_target = (
                        validate_position_permille(permille), force, speed
                    )
                except Exception as exc:
                    self.get_logger().error(
                        f"invalid GripCmd grip target: {exc}",
                        throttle_duration_sec=2.0,
                    )

        # 解析旋转目标
        rotate_target = None
        if bool(msg.rotate_cmd):
            try:
                angle_mode, angle_deg = validate_rotate_target(
                    int(msg.angle_mode), int(msg.angle_deg)
                )
                r_force = resolve_force_pct(
                    int(msg.rotate_force_pct), self._default_rotate_force
                )
                r_speed = resolve_speed_pct(
                    int(msg.rotate_speed_pct), self._default_rotate_speed
                )
                rotate_target = (angle_mode, angle_deg, r_force, r_speed)
            except Exception as exc:
                self.get_logger().error(
                    f"invalid GripCmd rotate target: {exc}",
                    throttle_duration_sec=2.0,
                )
        else:
            self._last_rotate_target = None

        grip_changed = (
            grip_target is not None and grip_target != self._last_grip_target
        )
        rotate_changed = (
            rotate_target is not None
            and rotate_target != self._last_rotate_target
        )
        has_pending = self._pending_init or bool(self._pending_reset)
        if not (has_pending or grip_changed or rotate_changed):
            return

        if not self._cmd_lock.acquire(blocking=False):
            if has_pending:
                self.get_logger().warn(
                    "GripCmd flags deferred: another command is executing",
                    throttle_duration_sec=2.0,
                )
            return
        try:
            if self._pending_init:
                self.get_logger().info("GripCmd: initialize BOTH")
                self._driver.initialize(1, wait=False)
                self._pending_init = False
                self._last_grip_target = None
                self._last_rotate_target = None
                # 初始化未完成前不下发运动，周期 cmd 会在后续消息重试目标
                return
            if self._pending_reset:
                reset_value = self._pending_reset
                self._driver.reset_rotate(reset_value)
                self._pending_reset = 0
                self._last_rotate_target = None
            if grip_changed:
                try:
                    self._check_initialized_locked(False)
                except RgiDriverError as exc:
                    self.get_logger().warn(
                        f"GripCmd position ignored: {exc}",
                        throttle_duration_sec=2.0,
                    )
                else:
                    self._driver.start_move(*grip_target)
                    self._last_grip_target = grip_target
            if rotate_changed:
                try:
                    self._check_initialized_locked(True)
                except RgiDriverError as exc:
                    self.get_logger().warn(
                        f"GripCmd rotation ignored: {exc}",
                        throttle_duration_sec=2.0,
                    )
                else:
                    self._driver.start_rotate(*rotate_target)
                    self._last_rotate_target = rotate_target
        except Exception as exc:
            self.get_logger().error(f"GripCmd execution failed: {exc}")
        finally:
            self._release_cmd_lock()

    # ------------------------------------------------------------------
    # 服务回调
    # ------------------------------------------------------------------
    def _srv_get_state(self, request, response):
        try:
            snap = self._driver.read_snapshot()
            self._last_snapshot = snap
            self._last_snapshot_time = time.monotonic()
            response.success = True
            response.state = self._make_status_msg(snap)
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _srv_initialize(self, request, response):
        mode = int(request.mode)
        if mode == 0:
            mode = 1
        if mode not in (1, 2, 3, 10, 165):
            response.success = False
            response.message = f"unsupported init mode: {mode}"
            return response
        if mode == 165 and not self._allow_recalibrate:
            response.success = False
            response.message = (
                "recalibrate (mode 165) disabled; set allow_recalibrate:=true"
            )
            return response
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            if mode == 165:
                # 标定需等待完成并写 0x0300 保存（掉电保持），忽略 wait
                self._driver.recalibrate(
                    wait=True, timeout=self._init_timeout,
                    poll_interval=self._poll_interval,
                )
            else:
                self._driver.initialize(
                    mode, wait=bool(request.wait), timeout=self._init_timeout,
                    poll_interval=self._poll_interval,
                )
            snap = self._driver.read_snapshot()
            self._last_snapshot = snap
            self._last_snapshot_time = time.monotonic()
            response.success = True
            response.init_state = int(snap.init_state)
            response.rotate_init_state = int(snap.rotate_init_state)
            response.error_code = int(snap.error_code)
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    def _srv_move(self, request, response):
        try:
            permille = validate_position_permille(request.position_permille)
            force = resolve_force_pct(request.force_pct, self._default_force)
            speed = resolve_speed_pct(request.speed_pct, self._default_speed)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            return response
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            self._check_initialized_locked(False)
            self._driver.start_move(permille, force, speed)
            if request.wait:
                status, pos = self._driver.wait_for_move(
                    self._motion_timeout, self._poll_interval
                )
            else:
                status, pos = 0, permille
            snap = self._read_snapshot_safe()
            response.grip_state = int(status)
            response.position_permille = int(
                snap.position_permille if snap is not None else pos
            )
            response.error_code = int(snap.error_code) if snap is not None else 0
            if request.wait and int(status) == 3:
                response.success = False
                response.message = "gripper dropped object during motion"
            else:
                response.success = True
                response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    def _srv_rotate(self, request, response):
        try:
            angle_mode, angle_deg = validate_rotate_target(
                request.angle_mode, request.angle_deg
            )
            force = resolve_force_pct(
                request.force_pct, self._default_rotate_force
            )
            speed = resolve_speed_pct(
                request.speed_pct, self._default_rotate_speed
            )
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            return response
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            self._check_initialized_locked(True)
            self._driver.start_rotate(angle_mode, angle_deg, force, speed)
            if request.wait:
                status, angle = self._driver.wait_for_rotate(
                    self._rotate_timeout, self._poll_interval
                )
            else:
                status, angle = 0, int(angle_deg)
            snap = self._read_snapshot_safe()
            response.rotate_state = int(status)
            response.angle_deg = int(snap.angle_deg if snap is not None else angle)
            response.error_code = int(snap.error_code) if snap is not None else 0
            if request.wait and int(status) in (2, 3):
                response.success = False
                response.message = f"rotation stalled (rotate_state={status})"
            else:
                response.success = True
                response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    def _srv_stop_rotate(self, request, response):
        # 不获取 _cmd_lock：旋转动作/等待类服务执行期间也必须能立即停止
        try:
            self._driver.stop_rotate()
            snap = self._read_snapshot_safe()
            response.success = True
            response.rotate_state = int(snap.rotate_state) if snap else 0
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _srv_reset_rotate(self, request, response):
        mode = int(request.mode)
        if mode not in (1, 2):
            response.success = False
            response.message = "reset mode must be 1(multi_turn) or 2(home)"
            return response
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            self._driver.reset_rotate(mode)
            snap = self._read_snapshot_safe()
            response.success = True
            response.angle_deg = int(snap.angle_deg) if snap else 0
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    def _srv_save(self, request, response):
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            self._driver.save()
            response.success = True
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    def _srv_recalibrate(self, request, response):
        if not self._allow_recalibrate:
            response.success = False
            response.message = (
                "recalibrate disabled; set allow_recalibrate:=true"
            )
            return response
        if not self._cmd_lock.acquire(blocking=False):
            response.success = False
            response.message = "busy: another command is executing"
            return response
        try:
            self._driver.recalibrate(
                wait=True, timeout=self._init_timeout,
                poll_interval=self._poll_interval,
            )
            snap = self._read_snapshot_safe()
            response.success = True
            response.init_state = int(snap.init_state) if snap else 0
            response.error_code = int(snap.error_code) if snap else 0
            response.message = "ok"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            self._release_cmd_lock()
        return response

    # ------------------------------------------------------------------
    # 动作回调
    # ------------------------------------------------------------------
    def _goal_callback(self, goal_request):
        if self._cmd_lock.locked():
            self.get_logger().warn("action goal rejected: command busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def _execute_move(self, goal_handle):
        goal = goal_handle.request
        result = MoveAction.Result()
        try:
            permille = validate_position_permille(goal.position_permille)
            force = resolve_force_pct(goal.force_pct, self._default_force)
            speed = resolve_speed_pct(goal.speed_pct, self._default_speed)
        except Exception as exc:
            result.success = False
            result.message = str(exc)
            goal_handle.abort()
            return result

        if not self._cmd_lock.acquire(blocking=False):
            result.success = False
            result.message = "busy: another command is executing"
            goal_handle.abort()
            return result
        try:
            try:
                self._check_initialized_locked(False)
            except RgiDriverError as exc:
                result.success = False
                result.message = str(exc)
                goal_handle.abort()
                return result

            self._driver.start_move(permille, force, speed)
            feedback_state = [0, permille]
            last_fb = [None, None]

            def on_feedback(pos: int, status: int):
                feedback_state[0] = status
                feedback_state[1] = pos
                if last_fb[0] == pos and last_fb[1] == status:
                    return
                last_fb[0], last_fb[1] = pos, status
                fb = MoveAction.Feedback()
                fb.position_permille = int(pos)
                fb.grip_state = int(status)
                goal_handle.publish_feedback(fb)

            try:
                status, pos = self._driver.wait_for_move(
                    self._motion_timeout,
                    self._poll_interval,
                    cancel_check=lambda: goal_handle.is_cancel_requested,
                    on_feedback=on_feedback,
                )
            except RgiCancelled as exc:
                result.success = False
                result.message = str(exc)
                result.grip_state = int(feedback_state[0])
                result.position_permille = int(feedback_state[1])
                goal_handle.canceled()
                return result

            snap = self._read_snapshot_safe()
            result.grip_state = int(status)
            result.position_permille = int(pos)
            result.error_code = int(snap.error_code) if snap else 0
            if int(status) == 3:
                result.success = False
                result.message = "gripper dropped object during motion"
                goal_handle.abort()
            else:
                result.success = True
                result.message = "ok"
                goal_handle.succeed()
            return result
        except Exception as exc:
            snap = self._read_snapshot_safe()
            result.success = False
            result.error_code = int(snap.error_code) if snap else 0
            result.grip_state = int(snap.grip_state) if snap else 0
            result.position_permille = int(
                snap.position_permille if snap else 0
            )
            result.message = str(exc)
            goal_handle.abort()
            return result
        finally:
            self._release_cmd_lock()

    def _execute_rotate(self, goal_handle):
        goal = goal_handle.request
        result = RotateAction.Result()
        try:
            angle_mode, angle_deg = validate_rotate_target(
                goal.angle_mode, goal.angle_deg
            )
            force = resolve_force_pct(
                goal.force_pct, self._default_rotate_force
            )
            speed = resolve_speed_pct(
                goal.speed_pct, self._default_rotate_speed
            )
        except Exception as exc:
            result.success = False
            result.message = str(exc)
            goal_handle.abort()
            return result

        if not self._cmd_lock.acquire(blocking=False):
            result.success = False
            result.message = "busy: another command is executing"
            goal_handle.abort()
            return result
        try:
            try:
                self._check_initialized_locked(True)
            except RgiDriverError as exc:
                result.success = False
                result.message = str(exc)
                goal_handle.abort()
                return result

            self._driver.start_rotate(angle_mode, angle_deg, force, speed)
            feedback_state = [0, 0]
            last_fb = [None, None]

            def on_feedback(angle: int, status: int):
                feedback_state[0] = status
                feedback_state[1] = angle
                if last_fb[0] == angle and last_fb[1] == status:
                    return
                last_fb[0], last_fb[1] = angle, status
                fb = RotateAction.Feedback()
                fb.angle_deg = int(angle)
                fb.rotate_state = int(status)
                goal_handle.publish_feedback(fb)

            try:
                status, angle = self._driver.wait_for_rotate(
                    self._rotate_timeout,
                    self._poll_interval,
                    cancel_check=lambda: goal_handle.is_cancel_requested,
                    on_feedback=on_feedback,
                )
            except RgiCancelled as exc:
                result.success = False
                result.message = str(exc)
                result.rotate_state = int(feedback_state[0])
                result.angle_deg = int(feedback_state[1])
                goal_handle.canceled()
                return result

            snap = self._read_snapshot_safe()
            result.rotate_state = int(status)
            result.angle_deg = int(angle)
            result.error_code = int(snap.error_code) if snap else 0
            if int(status) in (2, 3):
                result.success = False
                result.message = f"rotation stalled (rotate_state={status})"
                goal_handle.abort()
            else:
                result.success = True
                result.message = "ok"
                goal_handle.succeed()
            return result
        except Exception as exc:
            snap = self._read_snapshot_safe()
            result.success = False
            result.error_code = int(snap.error_code) if snap else 0
            result.rotate_state = int(snap.rotate_state) if snap else 0
            result.angle_deg = int(snap.angle_deg) if snap else 0
            result.message = str(exc)
            goal_handle.abort()
            return result
        finally:
            self._release_cmd_lock()

    # ------------------------------------------------------------------
    def destroy_node(self):
        try:
            self._driver.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RgiNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
