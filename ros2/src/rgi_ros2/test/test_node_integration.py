"""rgi_ros2 节点集成测试：mock 模式，通过 ROS 2 接口验证话题/服务/动作。"""
import math
import threading
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus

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
from rgi_ros2.node import RgiNode
from rgi_sdk import registers as R


class TestRgiNodeIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[
            "--ros-args",
            "-r", "__ns:=/rgi_test",
            "-p", "mock:=true",
            "-p", "stroke_m:=0.05",
            "-p", "poll_rate_hz:=20.0",
            "-p", "reconnect_interval_s:=0.2",
        ])
        cls.node = RgiNode()
        cls.helper = Node("rgi_test_client")
        cls.executor = MultiThreadedExecutor(num_threads=6)
        cls.executor.add_node(cls.node)
        cls.executor.add_node(cls.helper)
        cls.spin_thread = threading.Thread(
            target=cls.executor.spin, daemon=True
        )
        cls.spin_thread.start()

        cls.states = []
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        cls.state_sub = cls.helper.create_subscription(
            GripStatus, "state", lambda m: cls.states.append(m), qos
        )
        cls.cmd_pub = cls.helper.create_publisher(GripCmd, "cmd", qos)
        cls.clients = {
            "get_state": cls.helper.create_client(GetState, "get_state"),
            "initialize": cls.helper.create_client(Initialize, "initialize"),
            "move": cls.helper.create_client(Move, "move"),
            "rotate": cls.helper.create_client(Rotate, "rotate"),
            "stop_rotate": cls.helper.create_client(StopRotate, "stop_rotate"),
            "reset_rotate": cls.helper.create_client(
                ResetRotate, "reset_rotate"
            ),
            "save": cls.helper.create_client(Save, "save"),
            "recalibrate": cls.helper.create_client(Recalibrate, "recalibrate"),
        }
        cls.move_action = ActionClient(cls.helper, MoveAction, "move")
        cls.rotate_action = ActionClient(cls.helper, RotateAction, "rotate")

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.spin_thread.join(timeout=2.0)
        cls.node.destroy_node()
        cls.helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    # ---- helpers ----
    def wait_for(self, predicate, timeout=5.0, desc="condition"):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        raise AssertionError(f"timeout waiting for {desc}")

    def call(self, name, request, timeout=5.0):
        client = self.clients[name]
        self.assertTrue(client.wait_for_service(timeout_sec=3.0),
                        f"service {name} unavailable")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                return future.result()
            time.sleep(0.01)
        raise AssertionError(f"timeout calling service {name}")

    def wait_state(self, predicate, timeout=5.0, desc="state"):
        def check():
            for msg in reversed(self.states):
                if predicate(msg):
                    return msg
            return None
        return self.wait_for(check, timeout, desc)

    def wait_new_state(self, predicate, timeout=5.0, desc="state"):
        start = len(self.states)

        def check():
            for msg in list(self.states[start:]):
                if predicate(msg):
                    return msg
            return None
        return self.wait_for(check, timeout, desc)

    def write_frames(self):
        transport = self.node._driver._fixed_transport
        return [f for f in list(transport.frames)
                if len(f) >= 2 and f[1] == 0x06]

    def send_action_goal(self, client, goal, timeout=5.0,
                         feedback_callback=None):
        self.assertTrue(client.wait_for_server(timeout_sec=3.0))
        future = client.send_goal_async(
            goal, feedback_callback=feedback_callback
        )
        goal_handle = self.wait_for_future(future, timeout, "goal accept")
        self.assertTrue(goal_handle.accepted, "goal rejected")
        result_future = goal_handle.get_result_async()
        return goal_handle, result_future

    def wait_for_future(self, future, timeout=5.0, desc="future"):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                return future.result()
            time.sleep(0.01)
        raise AssertionError(f"timeout waiting for {desc}")

    # ---- test ----
    def test_full_flow(self):
        # 1) 初始状态 topic
        msg = self.wait_state(lambda m: True, desc="first state")
        self.assertEqual(msg.init_state, 0)
        self.assertEqual(msg.homed, 0)
        self.assertEqual(msg.position_permille, 1000)
        self.assertAlmostEqual(msg.pos, 0.05, places=6)
        self.assertTrue(math.isnan(msg.vel))
        self.assertTrue(math.isnan(msg.cur))
        self.assertEqual(msg.error_code, 0)

        # 2) get_state 服务
        resp = self.call("get_state", GetState.Request())
        self.assertTrue(resp.success)
        self.assertEqual(resp.state.init_state, 0)

        # 3) 未初始化时 move 服务应失败
        req = Move.Request(position_permille=500, force_pct=50,
                           speed_pct=50, wait=True)
        resp = self.call("move", req)
        self.assertFalse(resp.success)
        self.assertIn("not initialized", resp.message)

        # 4) 初始化服务
        resp = self.call("initialize", Initialize.Request(mode=1, wait=True))
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.init_state, 1)
        self.assertEqual(resp.rotate_init_state, 1)
        self.wait_state(lambda m: m.init_state == 1 and m.homed == 1,
                        desc="initialized state")

        # 5) move 服务（wait=true）
        resp = self.call("move", req)
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.grip_state, 1)
        self.assertEqual(resp.position_permille, 500)
        self.wait_state(lambda m: m.position_permille == 500,
                        desc="position 500")
        self.assertAlmostEqual(
            self.wait_state(lambda m: m.position_permille == 500).pos,
            0.025, places=6,
        )
        # 非法位置
        resp = self.call("move", Move.Request(
            position_permille=1001, force_pct=50, speed_pct=50, wait=False))
        self.assertFalse(resp.success)

        # 6) rotate 服务（绝对 90°）
        resp = self.call("rotate", Rotate.Request(
            angle_mode=0, angle_deg=90, force_pct=30, speed_pct=30, wait=True))
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.rotate_state, 1)
        self.assertEqual(resp.angle_deg, 90)
        self.wait_state(lambda m: m.angle_deg == 90, desc="angle 90")

        # 7) rotate 动作（相对 -30° -> 60°）并检查 feedback
        goal = RotateAction.Goal(angle_mode=1, angle_deg=-30,
                                 force_pct=30, speed_pct=30)
        rotate_feedbacks = []
        _, result_future = self.send_action_goal(
            self.rotate_action, goal,
            feedback_callback=lambda fb: rotate_feedbacks.append(fb),
        )
        wrapped = self.wait_for_future(result_future, 5.0, "rotate result")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(wrapped.result.success, wrapped.result.message)
        self.assertEqual(wrapped.result.rotate_state, 1)
        self.assertEqual(wrapped.result.angle_deg, 60)

        # 8) move 动作并检查 feedback
        goal = MoveAction.Goal(position_permille=1000, force_pct=50,
                               speed_pct=50)
        move_feedbacks = []
        goal_handle, result_future = self.send_action_goal(
            self.move_action, goal,
            feedback_callback=lambda fb: move_feedbacks.append(fb),
        )
        wrapped = self.wait_for_future(result_future, 5.0, "move result")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(wrapped.result.success, wrapped.result.message)
        self.assertEqual(wrapped.result.grip_state, 1)
        self.assertEqual(wrapped.result.position_permille, 1000)
        self.assertGreaterEqual(len(move_feedbacks), 1)

        # 9) stop_rotate / reset_rotate / save / recalibrate
        resp = self.call("stop_rotate", StopRotate.Request())
        self.assertTrue(resp.success, resp.message)
        resp = self.call("reset_rotate", ResetRotate.Request(mode=1))
        self.assertTrue(resp.success, resp.message)
        resp = self.call("reset_rotate", ResetRotate.Request(mode=2))
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.angle_deg, 0)
        resp = self.call("save", Save.Request())
        self.assertTrue(resp.success, resp.message)
        resp = self.call("recalibrate", Recalibrate.Request())
        self.assertFalse(resp.success)
        self.assertIn("disabled", resp.message)

        # 10) cmd 话题：位置 + 旋转目标（pos=0.01m -> 200‰，angle=45°）
        def make_cmd(**kwargs):
            msg = GripCmd()
            msg.mode = 0
            msg.pos = 0.01
            msg.force_pct = 50
            msg.speed_pct = 50
            msg.rotate_cmd = True
            msg.angle_deg = 45
            msg.angle_mode = 0
            msg.rotate_force_pct = 30
            msg.rotate_speed_pct = 30
            for k, v in kwargs.items():
                setattr(msg, k, v)
            return msg

        self.cmd_pub.publish(make_cmd())
        self.wait_new_state(
            lambda m: m.position_permille == 200 and m.angle_deg == 45,
            desc="cmd topic target 200/45",
        )
        # 重复发布完全相同命令不应产生新的 0x06 写事务
        writes_before = len(self.write_frames())
        for _ in range(5):
            self.cmd_pub.publish(make_cmd())
        time.sleep(0.3)
        self.assertEqual(len(self.write_frames()), writes_before)

        # 11) cmd 话题 reset 边沿触发（只触发一次；reset=2 转到 0°）
        self.cmd_pub.publish(make_cmd(
            pos=float("nan"), rotate_cmd=False, reset=2))
        self.wait_new_state(lambda m: m.angle_deg == 0,
                            desc="reset via cmd topic")
        writes_after_reset = len(self.write_frames())
        for _ in range(3):
            self.cmd_pub.publish(make_cmd(
                pos=float("nan"), rotate_cmd=False, reset=2))
        time.sleep(0.3)
        self.assertEqual(len(self.write_frames()), writes_after_reset)

        # 12) 断开通信后节点应自动关闭端口并重连（mock silent）
        transport = self.node._driver._fixed_transport
        before = len(self.states)
        transport.silent = True
        time.sleep(2.0)
        transport.silent = False
        self.wait_for(lambda: self.node._driver.connected and
                      len(self.states) > before,
                      timeout=8.0, desc="reconnected state publish")
        self.assertEqual(self.node._driver.read_snapshot().init_state, 1)

        # 13) 动作取消（旋转动作取消时下发停止）
        transport.motion_duration = 1.0
        goal = RotateAction.Goal(angle_mode=0, angle_deg=120,
                                 force_pct=30, speed_pct=30)
        goal_handle, result_future = self.send_action_goal(
            self.rotate_action, goal)
        time.sleep(0.15)
        cancel_future = goal_handle.cancel_goal_async()
        cancel_resp = self.wait_for_future(cancel_future, 3.0, "cancel resp")
        self.assertTrue(cancel_resp.goals_canceling)
        wrapped = self.wait_for_future(result_future, 5.0, "canceled result")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_CANCELED)
        self.assertFalse(wrapped.result.success)
        self.assertIn("canceled", wrapped.result.message)
        transport.motion_duration = 0.05

        # 14) 运行中的旋转动作可被 stop_rotate 服务立即停止（不被 busy 拒绝）
        transport.motion_duration = 1.0
        goal = RotateAction.Goal(angle_mode=0, angle_deg=120,
                                 force_pct=30, speed_pct=30)
        _, result_future = self.send_action_goal(self.rotate_action, goal)
        time.sleep(0.15)
        t0 = time.monotonic()
        resp = self.call("stop_rotate", StopRotate.Request(), timeout=1.0)
        self.assertTrue(resp.success, resp.message)
        wrapped = self.wait_for_future(result_future, 2.0, "stopped rotate result")
        self.assertLess(time.monotonic() - t0, 0.8)
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(wrapped.result.success, wrapped.result.message)
        self.assertEqual(wrapped.result.rotate_state, 1)
        transport.motion_duration = 0.05

        # 15) 等待中的 rotate 服务也可被 stop_rotate 停止
        transport.motion_duration = 1.0
        rotate_client = self.clients["rotate"]
        self.assertTrue(rotate_client.wait_for_service(timeout_sec=3.0))
        service_future = rotate_client.call_async(Rotate.Request(
            angle_mode=0, angle_deg=90, force_pct=30, speed_pct=30, wait=True))
        time.sleep(0.2)
        resp = self.call("stop_rotate", StopRotate.Request(), timeout=1.0)
        self.assertTrue(resp.success, resp.message)
        service_resp = self.wait_for_future(service_future, 2.0,
                                            "stopped rotate service")
        self.assertTrue(service_resp.success, service_resp.message)
        self.assertEqual(service_resp.rotate_state, 1)
        transport.motion_duration = 0.05

        # 16) cmd 话题 stop 边沿在动作执行期间生效
        transport.motion_duration = 1.0
        goal = RotateAction.Goal(angle_mode=0, angle_deg=120,
                                 force_pct=30, speed_pct=30)
        _, result_future = self.send_action_goal(self.rotate_action, goal)
        time.sleep(0.15)
        self.cmd_pub.publish(make_cmd(
            pos=float("nan"), rotate_cmd=False, stop=1))
        wrapped = self.wait_for_future(result_future, 2.0, "cmd stop result")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(wrapped.result.success, wrapped.result.message)
        transport.motion_duration = 0.05

        # 17) 忙时 reset 边沿不丢失：挂起并在后续 cmd 消息执行
        transport.motion_duration = 1.0
        goal = RotateAction.Goal(angle_mode=0, angle_deg=120,
                                 force_pct=30, speed_pct=30)
        _, result_future = self.send_action_goal(self.rotate_action, goal)
        time.sleep(0.15)
        self.cmd_pub.publish(make_cmd(
            pos=float("nan"), rotate_cmd=False, reset=2))
        time.sleep(0.1)
        wrapped = self.wait_for_future(result_future, 2.0,
                                       "rotate result before deferred reset")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(wrapped.result.angle_deg, 120)
        # 下一条 cmd 消息（reset 回 0）触发挂起的 reset 执行
        self.cmd_pub.publish(make_cmd(pos=float("nan"), rotate_cmd=False))
        self.wait_new_state(lambda m: m.angle_deg == 0,
                            desc="deferred reset executed")
        transport.motion_duration = 0.05

        # 18) initialize mode=165 需白名单，等待完成并自动保存
        transport.saved = False
        resp = self.call("initialize", Initialize.Request(mode=165, wait=True))
        self.assertFalse(resp.success)
        self.assertIn("disabled", resp.message)
        self.node._allow_recalibrate = True
        try:
            resp = self.call("initialize", Initialize.Request(mode=165, wait=True),
                             timeout=3.0)
            self.assertTrue(resp.success, resp.message)
            self.assertEqual(resp.init_state, 1)
            self.assertEqual(resp.rotate_init_state, 1)
            self.assertTrue(transport.saved)
        finally:
            self.node._allow_recalibrate = False

        # 19) 命令执行期间：服务返回 busy，新动作目标被拒绝
        transport.motion_duration = 1.0
        goal = RotateAction.Goal(angle_mode=0, angle_deg=120,
                                 force_pct=30, speed_pct=30)
        _, result_future = self.send_action_goal(self.rotate_action, goal)
        time.sleep(0.15)
        resp = self.call("move", Move.Request(
            position_permille=500, force_pct=50, speed_pct=50, wait=False),
            timeout=1.0)
        self.assertFalse(resp.success)
        self.assertIn("busy", resp.message)
        future = self.rotate_action.send_goal_async(RotateAction.Goal(
            angle_mode=0, angle_deg=10, force_pct=30, speed_pct=30))
        rejected = self.wait_for_future(future, 2.0, "rejected goal")
        self.assertFalse(rejected.accepted)
        resp = self.call("stop_rotate", StopRotate.Request(), timeout=1.0)
        self.assertTrue(resp.success, resp.message)
        wrapped = self.wait_for_future(result_future, 2.0, "busy test result")
        self.assertEqual(wrapped.status, GoalStatus.STATUS_SUCCEEDED)
        transport.motion_duration = 0.05

        # 20) cmd_timeout_s > 0 时 cmd 断流自动停止旋转
        transport.motion_duration = 1.0
        self.node._cmd_timeout = 0.25
        t0 = time.monotonic()
        try:
            self.cmd_pub.publish(make_cmd(
                pos=float("nan"), rotate_cmd=True, angle_deg=45))
            self.wait_new_state(lambda m: m.rotate_state == 0,
                                timeout=1.0, desc="rotate started via cmd")
            self.wait_new_state(
                lambda m: m.rotate_state == 1 and m.angle_deg == 0,
                timeout=1.5, desc="cmd timeout rotate stop",
            )
            self.assertLess(time.monotonic() - t0, 0.9)
        finally:
            self.node._cmd_timeout = 0.0
            transport.motion_duration = 0.05

        # 21) auto_initialize_on_start：未初始化时自动发送初始化并确认完成
        transport.registers[R.REG_INIT_STATUS] = 0
        transport.registers[R.REG_ROTATE_INIT_STATUS] = 0
        self.node._auto_init = True
        self.node._auto_init_done = False
        self.node._auto_init_sent_at = None
        try:
            start = len(self.states)
            self.wait_for(lambda: self.node._auto_init_done,
                          timeout=3.0, desc="auto init completed")
            self.wait_for(
                lambda: any(
                    m.init_state == 1 and m.rotate_init_state == 1
                    and m.homed == 1
                    for m in list(self.states[start:])
                ),
                timeout=2.0, desc="auto init state published",
            )
        finally:
            self.node._auto_init = False

        # 22) 异常终端状态：夹持 DROPPED / 旋转堵转 → success=False
        transport.simulate_drop = True
        resp = self.call("move", Move.Request(
            position_permille=500, force_pct=50, speed_pct=50, wait=True))
        self.assertFalse(resp.success)
        self.assertEqual(resp.grip_state, 3)
        self.assertIn("dropped", resp.message)
        transport.simulate_drop = False
        resp = self.call("move", Move.Request(
            position_permille=1000, force_pct=50, speed_pct=50, wait=True))
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.grip_state, 1)

        transport.simulate_stall = True
        try:
            resp = self.call("rotate", Rotate.Request(
                angle_mode=0, angle_deg=10, force_pct=30, speed_pct=30,
                wait=True))
            self.assertFalse(resp.success)
            self.assertEqual(resp.rotate_state, 2)
            self.assertIn("stalled", resp.message)
            goal = RotateAction.Goal(angle_mode=0, angle_deg=45,
                                     force_pct=30, speed_pct=30)
            _, result_future = self.send_action_goal(self.rotate_action, goal)
            wrapped = self.wait_for_future(result_future, 3.0,
                                           "stalled rotate result")
            self.assertEqual(wrapped.status, GoalStatus.STATUS_ABORTED)
            self.assertFalse(wrapped.result.success)
            self.assertEqual(wrapped.result.rotate_state, 2)
            self.assertIn("stalled", wrapped.result.message)
        finally:
            transport.simulate_stall = False
        resp = self.call("rotate", Rotate.Request(
            angle_mode=0, angle_deg=0, force_pct=30, speed_pct=30, wait=True))
        self.assertTrue(resp.success, resp.message)
        self.assertEqual(resp.angle_deg, 0)


if __name__ == "__main__":
    unittest.main()
