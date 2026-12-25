"""RgiDriver + MockRgiTransport 离线单元测试（不依赖 ROS 2 环境）。"""
import time
import unittest

from rgi_ros2.driver import (
    RgiCancelled,
    RgiDriver,
    RgiValidationError,
    resolve_force_pct,
    resolve_speed_pct,
    validate_position_permille,
    validate_rotate_target,
)
from rgi_ros2.mock import MockRgiTransport
from rgi_sdk import RGIException


class TestValidation(unittest.TestCase):
    def test_force_speed(self):
        self.assertEqual(resolve_force_pct(0, 50), 50)
        self.assertEqual(resolve_force_pct(20, 50), 20)
        self.assertEqual(resolve_speed_pct(0, 30), 30)
        self.assertEqual(resolve_speed_pct(100, 30), 100)
        with self.assertRaises(RgiValidationError):
            resolve_force_pct(19, 50)
        with self.assertRaises(RgiValidationError):
            resolve_speed_pct(101, 50)

    def test_position_angle(self):
        self.assertEqual(validate_position_permille(1000), 1000)
        with self.assertRaises(RgiValidationError):
            validate_position_permille(1001)
        self.assertEqual(validate_rotate_target(0, 5275647), (0, 5275647))
        self.assertEqual(validate_rotate_target(1, -32768), (1, -32768))
        with self.assertRaises(RgiValidationError):
            validate_rotate_target(0, 5275648)
        with self.assertRaises(RgiValidationError):
            validate_rotate_target(1, 32768)
        with self.assertRaises(RgiValidationError):
            validate_rotate_target(2, 0)


class TestDriverWithMock(unittest.TestCase):
    def make_driver(self, **kwargs):
        transport = MockRgiTransport(motion_duration=0.02,
                                     init_duration=0.02, **kwargs)
        driver = RgiDriver(transport=transport)
        driver.try_connect()
        return driver, transport

    def test_snapshot_and_init(self):
        driver, _ = self.make_driver()
        snap = driver.read_snapshot()
        self.assertEqual(snap.init_state, 0)
        self.assertEqual(snap.position_permille, 1000)
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        snap = driver.read_snapshot()
        self.assertEqual(snap.init_state, 1)
        self.assertEqual(snap.rotate_init_state, 1)

    def test_move_and_grip(self):
        driver, _ = self.make_driver()
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        driver.start_move(500, 50, 50)
        status, pos = driver.wait_for_move(2.0, 0.01)
        self.assertEqual((status, pos), (1, 500))
        driver.close()
        self.assertFalse(driver.connected)
        with self.assertRaises(Exception):
            driver.read_snapshot()

    def test_object_gripped(self):
        driver, _ = self.make_driver(object_present=True,
                                     object_permille=400)
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        driver.start_move(0, 50, 50)
        status, pos = driver.wait_for_move(2.0, 0.01)
        self.assertEqual((status, pos), (2, 400))

    def test_rotate_abs_rel_and_cancel(self):
        driver, transport = self.make_driver()
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        driver.start_rotate(0, 90, 30, 30)
        self.assertEqual(driver.wait_for_rotate(2.0, 0.01), (1, 90))
        driver.start_rotate(1, -30, 30, 30)
        self.assertEqual(driver.wait_for_rotate(2.0, 0.01), (1, 60))
        # 取消旋转应发送停止指令并抛 RgiCancelled
        transport.motion_duration = 1.0
        driver.start_rotate(0, 180, 30, 30)
        calls = [0]

        def cancel_check():
            calls[0] += 1
            return calls[0] >= 2

        with self.assertRaises(RgiCancelled):
            driver.wait_for_rotate(2.0, 0.01, cancel_check=cancel_check)
        self.assertEqual(driver.read_snapshot().rotate_state, 1)

    def test_reset_and_save(self):
        driver, transport = self.make_driver()
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        driver.start_rotate(0, 45, 30, 30)
        driver.wait_for_rotate(2.0, 0.01)
        driver.reset_rotate(2)
        self.assertEqual(driver.read_snapshot().angle_deg, 0)
        driver.save()
        self.assertTrue(transport.saved)

    def test_recalibrate_saves(self):
        driver, transport = self.make_driver()
        transport.saved = False
        driver.recalibrate(wait=True, timeout=2.0, poll_interval=0.01)
        self.assertTrue(transport.saved)
        snap = driver.read_snapshot()
        self.assertEqual(snap.init_state, 1)
        self.assertEqual(snap.rotate_init_state, 1)

    def test_invalid_driver_params(self):
        for kwargs in (
            {"dev_id": 0},
            {"dev_id": 248},
            {"baudrate": 0},
            {"timeout": 0.0},
            {"retries": -1},
            {"stop_bits": 3},
            {"parity": "mark"},
        ):
            with self.assertRaises(ValueError, msg=str(kwargs)):
                RgiDriver(**kwargs)

    def test_mock_drop_stall_and_soft_reset(self):
        driver, transport = self.make_driver()
        driver.initialize(1, wait=True, timeout=2.0, poll_interval=0.01)
        transport.simulate_drop = True
        driver.start_move(200, 50, 50)
        self.assertEqual(driver.wait_for_move(2.0, 0.01), (3, 200))
        transport.simulate_drop = False
        transport.simulate_stall = True
        driver.start_rotate(0, 90, 30, 30)
        self.assertEqual(driver.wait_for_rotate(2.0, 0.01), (2, 0))
        transport.simulate_stall = False
        # 软件复位把累计角度折算到 ±360° 内，不运动
        driver.start_rotate(0, 400, 30, 30)
        driver.wait_for_rotate(2.0, 0.01)
        self.assertEqual(driver.read_snapshot().angle_deg, 400)
        driver.reset_rotate(1)
        self.assertEqual(driver.read_snapshot().angle_deg, 40)

    def test_mock_modbus_exception(self):
        driver, transport = self.make_driver()
        transport.force_exception = (0x03, 0x02)
        with self.assertRaises(RGIException):
            driver.read_snapshot()


if __name__ == "__main__":
    unittest.main()
