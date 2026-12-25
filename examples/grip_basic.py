#!/usr/bin/env python3
"""RGI 夹爪夹持控制示例：初始化 → 张开 → 闭合（夹物检测）→ 张开。

用法：
    python3 examples/grip_basic.py --port /dev/ttyUSB0 --id 1

注意：脚本会真实驱动夹爪运动，请确保行程内无障碍物。
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from rgi_sdk import GripStatus, InitMode, RGIGripper  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="RGI 夹爪夹持控制示例")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--id", dest="dev_id", type=int, default=1)
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    with RGIGripper(port=args.port, dev_id=args.dev_id,
                    baudrate=args.baud) as g:
        print(f"连接成功: 初始化状态={g.get_init_status()}, "
              f"位置={g.get_position_permille()}‰")
        if g.get_init_status() != 1:
            print("未初始化，执行夹持+旋转同时回零 (BOTH) ...")
            g.initialize_and_wait(InitMode.BOTH)

        print("移动到中间位置 500‰ ...")
        status = g.move(500, force=50, speed=50, wait=True)
        print(f"  状态={status}, 反馈={g.get_position_permille()}‰")

        print(f"张开到 {g.OPEN_PERMILLE}‰ ...")
        g.move(g.OPEN_PERMILLE, force=50, speed=50, wait=True)

        print(f"闭合到 {g.CLOSE_PERMILLE}‰ 并检测是否夹住物体 ...")
        status = g.move(g.CLOSE_PERMILLE, force=50, speed=50, wait=True)
        if status == GripStatus.GRIPPED:
            print(f"  夹住物体，停止位置={g.get_position_permille()}‰")
        elif status == GripStatus.ARRIVED:
            print("  到达闭合位置，未夹到物体")
        else:
            print(f"  夹持状态={status}, 位置={g.get_position_permille()}‰")

        print("恢复张开 ...")
        g.move(g.OPEN_PERMILLE, force=50, speed=50, wait=True)
        print(f"完成: 位置={g.get_position_permille()}‰, "
              f"错误码={g.get_error()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
