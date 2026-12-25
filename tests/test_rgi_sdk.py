"""RGI SDK 单元测试：不依赖真实硬件与 pyserial。"""
import unittest

from rgi_sdk import (
    RGIGripper,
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
    ErrorCode,
    GripStatus,
    InitMode,
    InitStatus,
    RotateStatus,
)
from rgi_sdk import registers as R
from rgi_sdk.transport import Transport


class FakeTransport(Transport):
    """按 Modbus 请求在内存寄存器表上自动应答的假从站。"""

    def __init__(self, registers=None, sequences=None,
                 exception_code=None, corrupt_crc=False, silent=False,
                 drop_reads=0):
        self.registers = dict(registers or {})
        self.sequences = {k: list(v) for k, v in (sequences or {}).items()}
        self.exception_code = exception_code
        self.corrupt_crc = corrupt_crc
        self.silent = silent
        self.drop_reads = drop_reads
        self.rx = bytearray()
        self.frames = []
        self.closed = False

    def _read_value(self, reg):
        seq = self.sequences.get(reg)
        if seq:
            value = seq.pop(0) if len(seq) > 1 else seq[0]
            self.registers[reg] = value
            return value
        return self.registers.get(reg, 0)

    def write(self, data):
        self.frames.append(bytes(data))
        if self.silent:
            return
        if not check_crc(data):
            return
        dev, func = data[0], data[1]
        if self.exception_code is not None:
            resp = append_crc(bytes((dev, func | 0x80, self.exception_code)))
            self.rx.extend(resp)
            return
        if func == 0x06:
            reg = (data[2] << 8) | data[3]
            val = (data[4] << 8) | data[5]
            self.registers[reg] = val
            resp = bytes(data)
        elif func == 0x03:
            if self.drop_reads > 0:
                self.drop_reads -= 1
                return
            reg = (data[2] << 8) | data[3]
            count = (data[4] << 8) | data[5]
            values = [self._read_value(reg + i) for i in range(count)]
            payload = bytearray((dev, 0x03, 2 * count))
            for value in values:
                payload.extend(((value >> 8) & 0xFF, value & 0xFF))
            resp = append_crc(bytes(payload))
        else:
            raise AssertionError(f"unexpected function code 0x{func:02X}")
        if self.corrupt_crc:
            resp = resp[:-1] + bytes((resp[-1] ^ 0xFF,))
        self.rx.extend(resp)

    def read(self, size):
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk

    def reset_input_buffer(self):
        self.rx.clear()

    def close(self):
        self.closed = True


def make_gripper(registers=None, sequences=None, **kwargs):
    transport = FakeTransport(registers=registers, sequences=sequences,
                              **kwargs)
    gripper = RGIGripper(transport=transport, dev_id=1, timeout=0.02)
    return gripper, transport


class TestManualVectors(unittest.TestCase):
    def test_manual_frames_have_expected_crc(self):
        self.assertEqual(
            build_write_single_request(1, 0x0100, 0x01).hex(" "),
            "01 06 01 00 00 01 49 f6",
        )
        self.assertEqual(
            build_write_single_request(1, 0x0100, 0xA5).hex(" "),
            "01 06 01 00 00 a5 48 4d",
        )
        self.assertEqual(
            build_write_single_request(1, 0x0101, 30).hex(" "),
            "01 06 01 01 00 1e 59 fe",
        )
        self.assertEqual(
            build_write_single_request(1, 0x0105, 180).hex(" "),
            "01 06 01 05 00 b4 98 40",
        )
        self.assertEqual(
            build_write_single_request(1, 0x0103, 1000).hex(" "),
            "01 06 01 03 03 e8 78 88",
        )
        self.assertEqual(
            build_read_request(1, 0x0202).hex(" "),
            "01 03 02 02 00 01 24 72",
        )
        self.assertEqual(
            build_read_request(1, 0x020A).hex(" "),
            "01 03 02 0a 00 01 a5 b0",
        )

    def test_crc_roundtrip(self):
        frame = build_write_single_request(7, 0x0107, 88)
        self.assertTrue(check_crc(frame))
        bad = frame[:-1] + bytes((frame[-1] ^ 0x01,))
        self.assertFalse(check_crc(bad))


class TestAngleEncoding(unittest.TestCase):
    def test_matches_manual_examples(self):
        low, high = encode_absolute_angle(180)
        self.assertEqual((low, high), (180, 0))
        self.assertEqual(low & 0xFFFF, 0x00B4)
        low, high = encode_absolute_angle(-360)
        self.assertEqual((low, high), (-360, 0))
        self.assertEqual(low & 0xFFFF, 0xFE98)

    def test_roundtrip_all_ranges(self):
        cases = {
            0: (0, 0),
            180: (180, 0),
            -360: (-360, 0),
            32767: (32767, 0),
            -32768: (-32768, 0),
            32768: (0, 1),
            -32769: (-1, -1),
            40000: (7232, 1),
            -40000: (-7232, -1),
            65536: (0, 2),
            -65536: (-32768, -1),
            5275647: (32767, 160),
            -5275648: (-32768, -160),
        }
        for angle, expect in cases.items():
            low, high = encode_absolute_angle(angle)
            self.assertEqual((low, high), expect, f"angle={angle}")
            decoded = decode_absolute_angle(low & 0xFFFF, high & 0xFFFF)
            self.assertEqual(decoded, angle, f"angle={angle}")

    def test_out_of_range(self):
        with self.assertRaises(ValueError) as ctx:
            encode_absolute_angle(5275648)
        self.assertIn("-5275648..5275647", str(ctx.exception))
        with self.assertRaises(ValueError):
            encode_absolute_angle(-5275649)


class TestGripperOperations(unittest.TestCase):
    def test_initialize_frame(self):
        g, t = make_gripper()
        g.initialize(InitMode.BOTH)
        self.assertEqual(t.frames[-1].hex(" "),
                         "01 06 01 00 00 01 49 f6")
        self.assertEqual(t.registers[R.REG_INIT], 0x01)

    def test_move_sequence(self):
        g, t = make_gripper()
        g.move(500, force=30, speed=50)
        self.assertEqual(t.registers[R.REG_FORCE], 30)
        self.assertEqual(t.registers[R.REG_SPEED], 50)
        self.assertEqual(t.registers[R.REG_POSITION], 500)
        self.assertEqual(t.frames[-1],
                         build_write_single_request(1, R.REG_POSITION, 500))

    def test_open_close_endpoints(self):
        g, t = make_gripper()
        g.open()
        self.assertEqual(t.registers[R.REG_POSITION], 1000)
        g.close()
        self.assertEqual(t.registers[R.REG_POSITION], 0)

    def test_validation(self):
        g, _ = make_gripper()
        with self.assertRaises(ValueError):
            g.set_force(19)
        with self.assertRaises(ValueError):
            g.set_force(101)
        with self.assertRaises(ValueError):
            g.set_speed(0)
        with self.assertRaises(ValueError):
            g.set_position(1001)
        with self.assertRaises(ValueError):
            g.set_rotate_force(10)
        with self.assertRaises(ValueError):
            g.rotate_relative(40000)

    def test_position_percent(self):
        g, t = make_gripper()
        g.set_position_percent(25.0)
        self.assertEqual(t.registers[R.REG_POSITION], 250)

    def test_rotate_absolute_within_range(self):
        g, t = make_gripper()
        g.rotate_to(180, speed=40, force=50)
        self.assertEqual(t.registers[R.REG_ROTATE_SPEED], 40)
        self.assertEqual(t.registers[R.REG_ROTATE_FORCE], 50)
        self.assertEqual(t.registers[R.REG_ANGLE_LOW], 180)
        self.assertNotIn(R.REG_ANGLE_HIGH, t.registers)
        self.assertEqual(t.frames[-1],
                         build_write_single_request(1, R.REG_ANGLE_LOW, 180))
        g.rotate_to(-360)
        self.assertEqual(t.registers[R.REG_ANGLE_LOW], 0xFE98)
        self.assertNotIn(R.REG_ANGLE_HIGH, t.registers)

    def test_rotate_high_word_handling(self):
        g, t = make_gripper()
        g.rotate_to(40000)
        # 高位 1 先写，再写低位 7232
        self.assertEqual(t.registers[R.REG_ANGLE_HIGH], 1)
        self.assertEqual(t.registers[R.REG_ANGLE_LOW], 7232)
        self.assertEqual(t.frames[-2],
                         build_write_single_request(1, R.REG_ANGLE_HIGH, 1))
        self.assertEqual(t.frames[-1],
                         build_write_single_request(1, R.REG_ANGLE_LOW, 7232))
        # 回到小角度时自动清零高位，避免残留
        g.rotate_to(180)
        self.assertEqual(t.registers[R.REG_ANGLE_HIGH], 0)
        self.assertEqual(t.registers[R.REG_ANGLE_LOW], 180)

    def test_rotate_relative(self):
        g, t = make_gripper()
        g.rotate_relative(-90)
        self.assertEqual(t.registers[R.REG_RELATIVE_ANGLE], 0xFFA6)
        self.assertEqual(t.frames[-1],
                         build_write_single_request(1, R.REG_RELATIVE_ANGLE,
                                                    0xFFA6))

    def test_rotate_stop_and_reset(self):
        g, t = make_gripper()
        g.rotate_stop()
        self.assertEqual(t.registers[R.REG_ROTATE_STOP], 1)
        g.reset_rotate("multi_turn")
        self.assertEqual(t.registers[R.REG_RESET_ROTATE], 0x01)
        g.reset_rotate("home")
        self.assertEqual(t.registers[R.REG_RESET_ROTATE], 0xA5)

    def test_read_feedbacks(self):
        g, _ = make_gripper(registers={
            R.REG_INIT_STATUS: 1,
            R.REG_GRIP_STATUS: 2,
            R.REG_POSITION_FEEDBACK: 250,
            R.REG_ERROR_FEEDBACK: 0,
            R.REG_ANGLE_FEEDBACK_LOW: 0,
            R.REG_ANGLE_FEEDBACK_HIGH: 1,
            R.REG_ROTATE_INIT_STATUS: 1,
            R.REG_ROTATE_STATUS: 1,
            R.REG_ANGLE_LOW: 0xFE98,
            R.REG_ANGLE_HIGH: 0,
        })
        self.assertEqual(g.get_init_status(), InitStatus.INITIALIZED)
        self.assertEqual(g.get_grip_status(), GripStatus.GRIPPED)
        self.assertTrue(g.is_gripped())
        self.assertEqual(g.get_position_permille(), 250)
        self.assertEqual(g.get_position_percent(), 25.0)
        self.assertEqual(g.get_error(), ErrorCode.NONE)
        self.assertEqual(g.get_angle(), 32768)
        self.assertEqual(g.get_rotate_init_status().value, 1)
        self.assertEqual(g.get_rotate_status(), RotateStatus.ARRIVED)
        self.assertEqual(g.get_set_angle(), -360)

    def test_wait_until_initialized(self):
        g, _ = make_gripper(
            sequences={R.REG_INIT_STATUS: [2, 2, 1]}
        )
        self.assertEqual(g.wait_until_initialized(timeout=1, poll_interval=0.001),
                         InitStatus.INITIALIZED)

    def test_wait_for_move(self):
        g, _ = make_gripper(
            sequences={R.REG_GRIP_STATUS: [0, 2, 2]}
        )
        status = g.wait_for_move(timeout=1, poll_interval=0.001)
        self.assertEqual(status, GripStatus.GRIPPED)
        self.assertTrue(g.wait_until_gripped(timeout=1))

    def test_wait_for_rotate(self):
        g, _ = make_gripper(
            sequences={R.REG_ROTATE_STATUS: [0, 1, 1]}
        )
        status = g.wait_for_rotate(timeout=1, poll_interval=0.001)
        self.assertEqual(status, RotateStatus.ARRIVED)

    def test_save_and_config(self):
        g, t = make_gripper()
        g.save()
        self.assertEqual(t.registers[R.REG_SAVE], 1)
        g.set_auto_init(True)
        self.assertEqual(t.registers[R.REG_AUTO_INIT], 1)
        g.set_rotate_stall_stop(True)
        self.assertEqual(t.registers[R.REG_ROTATE_STALL_STOP], 1)
        g.set_baudrate(57600)
        self.assertEqual(t.registers[R.REG_BAUDRATE], 1)
        g.set_parity("E")
        self.assertEqual(t.registers[R.REG_PARITY], 2)
        g.set_stop_bits(2)
        self.assertEqual(t.registers[R.REG_STOP_BITS], 1)

    def test_disconnect_closes_transport(self):
        g, t = make_gripper()
        with g:
            pass
        self.assertTrue(t.closed)

    def test_read_retry_after_dropped_frame(self):
        g, t = make_gripper(registers={R.REG_INIT_STATUS: 1},
                            drop_reads=1)
        self.assertEqual(g.get_init_status(), InitStatus.INITIALIZED)
        self.assertEqual(len(t.frames), 2)

    def test_read_retry_disabled(self):
        t = FakeTransport(registers={R.REG_INIT_STATUS: 1}, drop_reads=1)
        g = RGIGripper(transport=t, dev_id=1, timeout=0.02, retries=0)
        with self.assertRaises(RGITimeoutError):
            g.get_init_status()
        self.assertEqual(len(t.frames), 1)

    def test_read_registers_batch(self):
        g, t = make_gripper(registers={
            R.REG_INIT_STATUS: 1,
            R.REG_GRIP_STATUS: 2,
            R.REG_POSITION_FEEDBACK: 750,
        })
        values = g.read_registers(R.REG_INIT_STATUS, 3)
        self.assertEqual(values, [1, 2, 750])
        self.assertEqual(len(t.frames), 1)
        self.assertEqual(t.frames[0],
                         build_read_request(1, R.REG_INIT_STATUS, 3))
        with self.assertRaises(ValueError):
            g.read_registers(R.REG_INIT_STATUS, 0)


class TestErrors(unittest.TestCase):
    def test_modbus_exception(self):
        g, t = make_gripper(exception_code=0x02)
        with self.assertRaises(RGIException) as ctx:
            g.get_init_status()
        self.assertEqual(ctx.exception.exception_code, 0x02)
        self.assertEqual(ctx.exception.function_code, 0x03)
        # Modbus 异常是设备明确响应，不应重试
        self.assertEqual(len(t.frames), 1)
        with self.assertRaises(RGIException):
            g.set_force(50)

    def test_bad_crc(self):
        g, _ = make_gripper(corrupt_crc=True)
        with self.assertRaises(RGIProtocolError):
            g.get_init_status()

    def test_timeout(self):
        g, _ = make_gripper(silent=True)
        with self.assertRaises(RGITimeoutError):
            g.get_init_status()

    def test_wait_timeout(self):
        g, _ = make_gripper(
            sequences={R.REG_INIT_STATUS: [2]}
        )
        with self.assertRaises(RGITimeoutError):
            g.wait_until_initialized(timeout=0.02, poll_interval=0.001)


if __name__ == "__main__":
    unittest.main()
