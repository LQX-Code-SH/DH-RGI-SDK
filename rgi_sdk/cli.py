"""RGI 夹爪命令行工具。"""
from __future__ import annotations

import argparse
import json
import os
import sys
from enum import IntEnum

from . import registers as R
from .gripper import RGIGripper, scan_bus
from .protocol import RGIError


def _int_auto(text: str) -> int:
    return int(text, 0)


def _status_value(value):
    if isinstance(value, IntEnum):
        return {"code": int(value), "name": value.name}
    return {"code": int(value)}


def _collect_status(g: RGIGripper) -> dict:
    return {
        "dev_id": g.dev_id,
        "init": _status_value(g.get_init_status()),
        "grip": _status_value(g.get_grip_status()),
        "position_permille": g.get_position_permille(),
        "position_percent": g.get_position_percent(),
        "angle": g.get_angle(),
        "rotate_init": _status_value(g.get_rotate_init_status()),
        "rotate_status": _status_value(g.get_rotate_status()),
        "error": _status_value(g.get_error()),
    }


def _add_action_args(parser: argparse.ArgumentParser):
    parser.add_argument("--force", type=int, help="力 20..100%%")
    parser.add_argument("--speed", type=int, help="速度 1..100%%")
    parser.add_argument("--wait", action="store_true", help="等待动作结束")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="rgi",
        description="DH-Robotics RGI 系列夹爪控制工具（RS-485 Modbus-RTU）",
    )
    parser.add_argument(
        "--port", "-p", default=os.environ.get("RGI_PORT"),
        help="串口设备，如 /dev/ttyUSB0（或环境变量 RGI_PORT）",
    )
    parser.add_argument("--id", dest="dev_id", type=int, default=1,
                        help="Modbus 从站地址，默认 1")
    parser.add_argument("--baud", type=int, default=115200,
                        help="波特率，默认 115200")
    parser.add_argument("--parity", default="N", choices=("N", "E", "O"),
                        help="校验位 N/E/O，默认 N")
    parser.add_argument("--stopbits", type=float, default=1,
                        choices=(1, 2), help="停止位 1/2，默认 1")
    parser.add_argument("--timeout", type=float, default=0.2,
                        help="单帧通信超时（秒），默认 0.2")
    parser.add_argument("--retries", type=int, default=2,
                        help="读取失败自动重试次数，默认 2")

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("status", help="读取全部状态并输出 JSON")

    p_init = sub.add_parser("init", help="初始化夹爪")
    p_init.add_argument("--mode", default="both",
                        choices=("both", "gripper", "rotate",
                                 "rotate-single", "recalibrate"))
    p_init.add_argument("--no-wait", action="store_true",
                        help="仅发送命令，不等待初始化完成")
    p_init.add_argument("--save", action="store_true",
                        help="初始化后写保存（RECALIBRATE 模式下自动保存）")

    p_move = sub.add_parser("move", help="夹持移动到指定位置")
    p_move.add_argument("position", type=float, help="位置，默认单位千分比 0..1000")
    p_move.add_argument("--percent", action="store_true",
                        help="把 position 按百分比 0..100 解释")
    _add_action_args(p_move)

    p_open = sub.add_parser("open", help="张开到 1000‰")
    _add_action_args(p_open)

    p_close = sub.add_parser("close", help="闭合到 0‰")
    _add_action_args(p_close)

    p_rot = sub.add_parser("rotate", help="旋转到绝对角度（度）")
    p_rot.add_argument("angle", type=int)
    _add_action_args(p_rot)

    p_rel = sub.add_parser("rotate-rel", help="相对当前角度旋转（度）")
    p_rel.add_argument("angle", type=int)
    _add_action_args(p_rel)

    sub.add_parser("rotate-stop", help="停止旋转")

    p_reset = sub.add_parser("reset-rotate", help="复位旋转角度")
    p_reset.add_argument("--mode", default="multi_turn",
                         choices=("multi_turn", "home"))

    p_read = sub.add_parser("read", help="读取原始寄存器")
    p_read.add_argument("register", type=_int_auto)

    p_write = sub.add_parser("write", help="写原始寄存器")
    p_write.add_argument("register", type=_int_auto)
    p_write.add_argument("value", type=_int_auto)

    p_scan = sub.add_parser("scan", help="扫描总线上的 RGI 从站")
    p_scan.add_argument("--start", type=int, default=1)
    p_scan.add_argument("--end", type=int, default=247)
    p_scan.add_argument("--scan-timeout", type=float, default=0.05)

    sub.add_parser("save", help="保存参数到 Flash (0x0300=1)")

    p_auto = sub.add_parser("set-auto-init", help="上电自动初始化开关")
    p_auto.add_argument("state", choices=("on", "off"))

    p_stall = sub.add_parser("set-stall-stop", help="旋转堵转停转开关")
    p_stall.add_argument("state", choices=("on", "off"))

    p_id = sub.add_parser("set-id", help="修改 Modbus 从站地址")
    p_id.add_argument("new_id", type=int)
    p_id.add_argument("--save", action="store_true")

    p_baud = sub.add_parser("set-baud", help="修改波特率（需保存并重新上电）")
    p_baud.add_argument("baudrate", type=int,
                        choices=tuple(R.BAUDRATE_CODES.keys()))
    p_baud.add_argument("--save", action="store_true")

    return parser


INIT_MODE_MAP = {
    "both": R.InitMode.BOTH,
    "gripper": R.InitMode.GRIPPER,
    "rotate": R.InitMode.ROTATE,
    "rotate-single": R.InitMode.ROTATE_SINGLE_TURN,
    "recalibrate": R.InitMode.RECALIBRATE,
}


def _open_gripper(args) -> RGIGripper:
    if not args.port:
        raise ValueError("请通过 --port 或环境变量 RGI_PORT 指定串口设备")
    return RGIGripper(
        port=args.port,
        dev_id=args.dev_id,
        baudrate=args.baud,
        parity=args.parity,
        stopbits=args.stopbits,
        timeout=args.timeout,
        retries=args.retries,
    )


def _run(args) -> int:
    if args.command == "scan":
        found = scan_bus(port=args.port, baudrate=args.baud,
                         ids=range(args.start, args.end + 1),
                         timeout=args.scan_timeout,
                         parity=args.parity, stopbits=args.stopbits)
        print(json.dumps({"baudrate": args.baud, "found": found}))
        return 0

    with _open_gripper(args) as g:
        cmd = args.command
        if cmd == "status":
            print(json.dumps(_collect_status(g), ensure_ascii=False, indent=2))
        elif cmd == "init":
            mode = INIT_MODE_MAP[args.mode]
            if args.no_wait:
                g.initialize(mode)
                print(json.dumps({"sent": True, "mode": args.mode}))
            else:
                status = g.initialize_and_wait(mode)
                if args.save or mode == R.InitMode.RECALIBRATE:
                    g.save()
                print(json.dumps({"mode": args.mode,
                                  "init": _status_value(status)}))
        elif cmd == "move":
            permille = (int(round(args.position * 10))
                        if args.percent else int(args.position))
            status = g.move(permille, force=args.force, speed=args.speed,
                            wait=args.wait)
            result = {"permille": permille}
            if args.wait:
                result["status"] = _status_value(status)
            print(json.dumps(result))
        elif cmd in ("open", "close"):
            permille = (g.OPEN_PERMILLE if cmd == "open"
                        else g.CLOSE_PERMILLE)
            status = g.move(permille, force=args.force, speed=args.speed,
                            wait=args.wait)
            result = {"action": cmd, "permille": permille}
            if args.wait:
                result["status"] = _status_value(status)
            print(json.dumps(result))
        elif cmd == "rotate":
            status = g.rotate_to(args.angle, speed=args.speed, force=args.force,
                                 wait=args.wait)
            result = {"angle": args.angle}
            if args.wait:
                result["status"] = _status_value(status)
            print(json.dumps(result))
        elif cmd == "rotate-rel":
            status = g.rotate_relative(args.angle, speed=args.speed,
                                       force=args.force, wait=args.wait)
            result = {"relative_angle": args.angle}
            if args.wait:
                result["status"] = _status_value(status)
            print(json.dumps(result))
        elif cmd == "rotate-stop":
            g.rotate_stop()
            print(json.dumps({"stopped": True}))
        elif cmd == "reset-rotate":
            g.reset_rotate(args.mode)
            print(json.dumps({"reset": args.mode}))
        elif cmd == "read":
            print(json.dumps({"register": f"0x{args.register:04X}",
                              "value": g.read_register(args.register)}))
        elif cmd == "write":
            g.write_register(args.register, args.value & 0xFFFF)
            print(json.dumps({"register": f"0x{args.register:04X}",
                              "value": args.value & 0xFFFF}))
        elif cmd == "save":
            g.save()
            print(json.dumps({"saved": True}))
        elif cmd == "set-auto-init":
            enabled = args.state == "on"
            g.set_auto_init(enabled)
            print(json.dumps({"auto_init": args.state}))
        elif cmd == "set-stall-stop":
            enabled = args.state == "on"
            g.set_rotate_stall_stop(enabled)
            print(json.dumps({"rotate_stall_stop": args.state}))
        elif cmd == "set-id":
            g.set_device_id(args.new_id, save=args.save)
            print(json.dumps({"device_id": args.new_id}))
        elif cmd == "set-baud":
            g.set_baudrate(args.baudrate)
            if args.save:
                g.save()
            print(json.dumps({"baudrate": args.baudrate}))
        else:
            raise ValueError(f"未知命令: {cmd}")
    return 0


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return _run(args)
    except RGIError as exc:
        print(f"RGI 通信错误: {exc}", file=sys.stderr)
        return 1
    except (ValueError, ImportError, OSError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("已中断", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
