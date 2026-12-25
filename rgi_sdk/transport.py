"""字节流传输层：串口（pyserial，按需导入）与通用接口。"""
from __future__ import annotations

from typing import Optional


class Transport:
    """串口/仿真传输的最小接口，便于用假设备做单元测试。"""

    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read(self, size: int) -> bytes:
        raise NotImplementedError

    def reset_input_buffer(self) -> None:
        pass

    def close(self) -> None:
        pass


class SerialTransport(Transport):
    """基于 pyserial 的 USB-RS485 串口传输。"""

    def __init__(self, port: str, baudrate: int = 115200, bytesize: int = 8,
                 parity: str = "N", stopbits: Optional[float] = 1,
                 timeout: float = 0.1):
        try:
            import serial  # type: ignore
        except ImportError as exc:  # pragma: no cover - 环境相关
            raise ImportError(
                "需要 pyserial 才能打开串口，请先执行: pip install pyserial"
            ) from exc
        self.port = port
        self.baudrate = baudrate
        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=bytesize,
            parity=parity,
            stopbits=stopbits,
            timeout=timeout,
            write_timeout=timeout,
        )

    def write(self, data: bytes) -> None:
        self._serial.write(data)
        self._serial.flush()

    def read(self, size: int) -> bytes:
        return self._serial.read(size)

    def reset_input_buffer(self) -> None:
        self._serial.reset_input_buffer()

    def close(self) -> None:
        self._serial.close()
