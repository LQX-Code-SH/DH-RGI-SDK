#!/usr/bin/env python3
"""RGI 夹爪一键硬件自测脚本。

运行（在能看到 /dev/ttyUSB0 的本机终端）：
    python3 tests/hw_selftest.py --port /dev/ttyUSB0 --id 1 --out reports/hw_test_report.json

带夹物测试（会提示放入软物）：
    python3 tests/hw_selftest.py --port /dev/ttyUSB0 --id 1 --with-object

安全约定：默认不写 0x03xx 配置寄存器，不修改设备 ID/波特率/校验位。
测试前请确保夹爪空载、旋转范围与夹持行程内无障碍物。
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from rgi_sdk import (  # noqa: E402
    RGIGripper,
    RGIException,
    RGIProtocolError,
    RGITimeoutError,
    ErrorCode,
    GripStatus,
    InitMode,
    InitStatus,
    RotateInitStatus,
    RotateStatus,
)


def _enum_name(value) -> str:
    if hasattr(value, "name"):
        return f"{value.name}({int(value)})"
    return str(value)


class SelfTest:
    def __init__(self, port: str, dev_id: int, baudrate: int,
                 with_object: bool):
        self.port = port
        self.dev_id = dev_id
        self.baudrate = baudrate
        self.with_object = with_object
        self.g = RGIGripper(port=port, dev_id=dev_id, baudrate=baudrate,
                            timeout=0.3)
        self.results = []

    # ---- 记录工具 ----
    def add(self, name: str, passed: bool, detail: dict):
        self.results.append({
            "name": name,
            "passed": bool(passed),
            "detail": detail,
        })
        mark = "PASS" if passed else "FAIL"
        print(f"[{mark}] {name}: {json.dumps(detail, ensure_ascii=False)}")

    def run(self, name: str, fn):
        t0 = time.monotonic()
        try:
            passed, detail = fn()
        except Exception as exc:  # noqa: BLE001
            passed = False
            detail = {
                "error": f"{type(exc).__name__}: {exc}",
                "traceback": traceback.format_exc(limit=3),
            }
        detail = dict(detail)
        detail["elapsed_s"] = round(time.monotonic() - t0, 3)
        self.add(name, passed, detail)

    # ---- 测试项 ----
    def t_initial_status(self):
        g = self.g
        info = {
            "init": _enum_name(g.get_init_status()),
            "rotate_init": _enum_name(g.get_rotate_init_status()),
            "grip": _enum_name(g.get_grip_status()),
            "rotate_status": _enum_name(g.get_rotate_status()),
            "position_permille": g.get_position_permille(),
            "angle": g.get_angle(),
            "error": _enum_name(g.get_error()),
        }
        initialized = (g.get_init_status() == InitStatus.INITIALIZED and
                       g.get_rotate_init_status() ==
                       RotateInitStatus.INITIALIZED)
        if not initialized:
            info["note"] = "未初始化，脚本将空载执行 init --mode both"
            status = g.initialize_and_wait(InitMode.BOTH, timeout=10.0)
            info["init_after"] = _enum_name(status)
            initialized = (status == InitStatus.INITIALIZED and
                           g.get_rotate_init_status() ==
                           RotateInitStatus.INITIALIZED)
        return initialized, info

    def t_open_endpoint(self):
        g = self.g
        status = g.move(1000, force=30, speed=30, wait=True)
        time.sleep(0.05)
        pos = g.get_position_permille()
        detail = {"wait_status": _enum_name(status),
                  "position_permille": pos}
        passed = abs(pos - 1000) <= 30 and status != GripStatus.MOVING
        return passed, detail

    def t_mid_position(self):
        g = self.g
        status = g.move(500, force=30, speed=30, wait=True)
        time.sleep(0.05)
        pos = g.get_position_permille()
        detail = {"wait_status": _enum_name(status),
                  "position_permille": pos,
                  "expected_permille": 500}
        return abs(pos - 500) <= 30 and status != GripStatus.MOVING, detail

    def t_close_empty(self):
        g = self.g
        status = g.move(0, force=30, speed=30, wait=True)
        time.sleep(0.05)
        pos = g.get_position_permille()
        detail = {"wait_status": _enum_name(status),
                  "position_permille": pos}
        passed = pos <= 30 and status in (GripStatus.ARRIVED,
                                          GripStatus.GRIPPED)
        if not passed:
            detail["hint"] = (
                "空载闭合应到 0‰ 并返回 ARRIVED；若位置明显大于 0 且返回 "
                "GRIPPED，说明夹爪内有物体或遮挡（请空载后重测）"
            )
        return passed, detail

    def t_open_restore(self):
        g = self.g
        status = g.move(1000, force=30, speed=30, wait=True)
        time.sleep(0.05)
        pos = g.get_position_permille()
        detail = {"wait_status": _enum_name(status),
                  "position_permille": pos}
        return abs(pos - 1000) <= 30 and status != GripStatus.MOVING, detail

    def t_grip_object(self):
        g = self.g
        g.move(1000, force=30, speed=30, wait=True)
        print("\n>>> 请把一个软物/海绵放到两指之间，然后按回车继续...")
        try:
            input()
        except EOFError:
            pass
        status = g.move(0, force=40, speed=30, wait=True)
        time.sleep(0.05)
        pos = g.get_position_permille()
        detail = {"wait_status": _enum_name(status),
                  "position_permille": pos}
        passed = status == GripStatus.GRIPPED
        # 无论结果如何都张开释放
        g.move(1000, force=30, speed=30, wait=True)
        return passed, detail

    def t_rotate_positive(self):
        g = self.g
        status = g.rotate_to(90, speed=20, force=30, wait=True)
        time.sleep(0.05)
        angle = g.get_angle()
        detail = {"wait_status": _enum_name(status), "angle": angle,
                  "expected_angle": 90}
        return (status == RotateStatus.ARRIVED and
                abs(angle - 90) <= 2), detail

    def t_rotate_negative(self):
        g = self.g
        status = g.rotate_to(-90, speed=20, force=30, wait=True)
        time.sleep(0.05)
        angle = g.get_angle()
        detail = {"wait_status": _enum_name(status), "angle": angle,
                  "expected_angle": -90}
        return (status == RotateStatus.ARRIVED and
                abs(angle + 90) <= 2), detail

    def t_rotate_zero(self):
        g = self.g
        status = g.rotate_to(0, speed=20, force=30, wait=True)
        time.sleep(0.05)
        angle = g.get_angle()
        detail = {"wait_status": _enum_name(status), "angle": angle}
        return (status == RotateStatus.ARRIVED and
                abs(angle) <= 2), detail

    def t_rotate_relative(self):
        g = self.g
        status1 = g.rotate_relative(30, speed=20, force=30, wait=True)
        time.sleep(0.05)
        angle1 = g.get_angle()
        status2 = g.rotate_relative(-30, speed=20, force=30, wait=True)
        time.sleep(0.05)
        angle2 = g.get_angle()
        detail = {
            "plus30_status": _enum_name(status1),
            "plus30_angle": angle1,
            "minus30_status": _enum_name(status2),
            "minus30_angle": angle2,
        }
        passed = (status1 == RotateStatus.ARRIVED and
                  status2 == RotateStatus.ARRIVED and
                  abs(angle1 - 30) <= 2 and abs(angle2) <= 2)
        return passed, detail

    def t_rotate_stop(self):
        g = self.g
        g.rotate_to(720, speed=20, force=30, wait=False)
        time.sleep(0.15)
        g.rotate_stop()
        deadline = time.monotonic() + 1.5
        status = None
        while time.monotonic() < deadline:
            status = g.get_rotate_status()
            if status != RotateStatus.MOVING:
                break
            time.sleep(0.05)
        angle = g.get_angle()
        # 恢复到 0°
        restore = g.rotate_to(0, speed=20, force=30, wait=True)
        detail = {"after_stop_status": _enum_name(status),
                  "angle_after_stop": angle,
                  "restore_status": _enum_name(restore),
                  "restore_angle": g.get_angle()}
        passed = (status != RotateStatus.MOVING and
                  abs(angle) < 700 and restore == RotateStatus.ARRIVED)
        return passed, detail

    def t_reset_rotate_multi_turn(self):
        g = self.g
        g.rotate_to(0, speed=20, force=30, wait=True)
        g.reset_rotate("multi_turn")
        time.sleep(0.2)
        detail = {
            "angle": g.get_angle(),
            "set_angle": g.get_set_angle(),
            "rotate_status": _enum_name(g.get_rotate_status()),
        }
        return abs(detail["angle"]) <= 2, detail

    def t_timeout_handling(self):
        g = self.g
        other = RGIGripper(dev_id=99, transport=g.transport, timeout=0.05)
        t0 = time.monotonic()
        timed_out = False
        try:
            other.get_init_status()
        except RGITimeoutError:
            timed_out = True
        except Exception as exc:  # noqa: BLE001
            pass
        elapsed = round(time.monotonic() - t0, 3)
        # 确认原设备仍可通信
        ok_after = (g.get_init_status() == InitStatus.INITIALIZED)
        detail = {
            "wrong_id_timed_out": timed_out,
            "elapsed_s": elapsed,
            "real_device_still_ok": ok_after,
        }
        return timed_out and ok_after, detail

    def t_final_status(self):
        g = self.g
        error = g.get_error()
        detail = {
            "init": _enum_name(g.get_init_status()),
            "rotate_init": _enum_name(g.get_rotate_init_status()),
            "grip": _enum_name(g.get_grip_status()),
            "rotate_status": _enum_name(g.get_rotate_status()),
            "position_permille": g.get_position_permille(),
            "angle": g.get_angle(),
            "error": _enum_name(error),
        }
        return error == ErrorCode.NONE, detail

    def run_all(self):
        self.run("initial_status", self.t_initial_status)
        self.run("open_endpoint", self.t_open_endpoint)
        self.run("mid_position", self.t_mid_position)
        self.run("close_empty", self.t_close_empty)
        self.run("open_restore", self.t_open_restore)
        if self.with_object:
            self.run("grip_object", self.t_grip_object)
        self.run("rotate_positive_90", self.t_rotate_positive)
        self.run("rotate_negative_90", self.t_rotate_negative)
        self.run("rotate_zero", self.t_rotate_zero)
        self.run("rotate_relative", self.t_rotate_relative)
        self.run("rotate_stop", self.t_rotate_stop)
        self.run("reset_rotate_multi_turn",
                 self.t_reset_rotate_multi_turn)
        self.run("timeout_handling", self.t_timeout_handling)
        self.run("final_status", self.t_final_status)
        self.g.disconnect()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="RGI 夹爪硬件自测")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--id", dest="dev_id", type=int, default=1)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--with-object", action="store_true",
                        help="增加夹物检测（需要人工放入软物）")
    parser.add_argument("--out", default="reports/hw_test_report.json")
    args = parser.parse_args(argv)

    if args.with_object:
        print("提示：脚本开始阶段请保持夹爪空载，不要提前放物体；"
              "等出现“请把一个软物/海绵放到两指之间”提示时再放。")
    else:
        print("提示：测试开始前请确保夹爪空载、无遮挡。")
    tester = SelfTest(args.port, args.dev_id, args.baud, args.with_object)
    try:
        tester.run_all()
    except Exception as exc:  # noqa: BLE001
        print(f"测试中断: {type(exc).__name__}: {exc}", file=sys.stderr)
    passed = sum(1 for r in tester.results if r["passed"])
    failed = len(tester.results) - passed
    summary = {"total": len(tester.results), "passed": passed,
               "failed": failed}
    payload = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "port": args.port,
        "dev_id": args.dev_id,
        "baudrate": args.baud,
        "with_object": args.with_object,
        "summary": summary,
        "results": tester.results,
    }
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                        encoding="utf-8")
    print(f"\n汇总: {passed}/{len(tester.results)} 通过, {failed} 失败")
    print(f"报告已写入: {out_path.resolve()}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
