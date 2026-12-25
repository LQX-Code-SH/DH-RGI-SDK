"""允许通过 `python -m rgi_sdk` 运行命令行工具。"""
import sys

from .cli import main

if __name__ == "__main__":
    sys.exit(main())
