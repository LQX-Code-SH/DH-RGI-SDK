#!/usr/bin/env python3
"""RGI 夹爪状态读取示例（只读，不触发任何运动）。

用法：
    python3 examples/status_reader.py --port /dev/ttyUSB0 --id 1
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from rgi_sdk import RGIGripper  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="读取 RGI 夹爪状态")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--id", dest="dev_id", type=int, default=1)
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    with RGIGripper(port=args.port, dev_id=args.dev_id,
                    baudrate=args.baud) as g:
        print(f"初始化状态   : {g.get_init_status()}")
        print(f"夹持状态     : {g.get_grip_status()}")
        print(f"位置(‰)      : {g.get_position_permille()} "
              f"({g.get_position_percent():.1f}%)")
        print(f"旋转初始化   : {g.get_rotate_init_status()}")
        print(f"旋转状态     : {g.get_rotate_status()}")
        print(f"实时角度(°)  : {g.get_angle()}")
        print(f"错误码       : {g.get_error()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
