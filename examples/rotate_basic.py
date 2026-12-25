#!/usr/bin/env python3
"""RGI 夹爪旋转控制示例：绝对角度 → 相对角度 → 回到 0°。

用法：
    python3 examples/rotate_basic.py --port /dev/ttyUSB0 --id 1

正角度从夹爪正面看为顺时针；请确保旋转范围内无障碍物。
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from rgi_sdk import InitMode, RGIGripper  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="RGI 夹爪旋转控制示例")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--id", dest="dev_id", type=int, default=1)
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    with RGIGripper(port=args.port, dev_id=args.dev_id,
                    baudrate=args.baud) as g:
        if g.get_init_status() != 1 or g.get_rotate_init_status() != 1:
            print("未初始化，执行夹持+旋转同时回零 (BOTH) ...")
            g.initialize_and_wait(InitMode.BOTH)

        print("绝对旋转到 90° ...")
        g.rotate_to(90, speed=30, force=30, wait=True)
        print(f"  实时角度={g.get_angle()}°")

        print("相对旋转 -30° ...")
        g.rotate_relative(-30, speed=30, force=30, wait=True)
        print(f"  实时角度={g.get_angle()}°")

        print("绝对旋转回到 0° ...")
        g.rotate_to(0, speed=30, force=30, wait=True)
        print(f"完成: 实时角度={g.get_angle()}°, 错误码={g.get_error()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
