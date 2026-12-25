"""RGI 系列寄存器地址与枚举（来源：RGI 产品操作手册 V3.1 第 2 章表 2.2/2.3）。"""
from __future__ import annotations

from enum import IntEnum

# ---- 控制寄存器（写）----
REG_INIT = 0x0100              # 初始化夹爪
REG_FORCE = 0x0101             # 夹持力 20..100 %
REG_RESERVED = 0x0102          # 预留
REG_POSITION = 0x0103          # 位置 0..1000 ‰
REG_SPEED = 0x0104             # 速度 1..100 %
REG_ANGLE_LOW = 0x0105         # 绝对旋转角度低位 -32768..32767（写入即触发旋转）
REG_ANGLE_HIGH = 0x0106        # 绝对旋转角度高位 -160..160（溢出个数，勿随意写）
REG_ROTATE_SPEED = 0x0107      # 旋转速度 1..100 %
REG_ROTATE_FORCE = 0x0108      # 旋转力 20..100 %
REG_RELATIVE_ANGLE = 0x0109    # 相对旋转角度 -32768..32767（完成后自动归 0）

# ---- 反馈寄存器（只读）----
REG_INIT_STATUS = 0x0200       # 0 未初始化 / 1 初始化成功 / 2 初始化中
REG_GRIP_STATUS = 0x0201       # 0 运动中 / 1 到达位置(未夹到) / 2 夹住 / 3 掉落
REG_POSITION_FEEDBACK = 0x0202 # 实时位置 0..1000 ‰
REG_ERROR_FEEDBACK = 0x0205    # 0 无 / 04 过热 / 08 过载 / 11 过速
REG_ANGLE_FEEDBACK_LOW = 0x0208
REG_ANGLE_FEEDBACK_HIGH = 0x0209
REG_ROTATE_INIT_STATUS = 0x020A  # 0 未初始化 / 1 初始化成功 / 2 正在初始化
REG_ROTATE_STATUS = 0x020B       # 0 运动中 / 1 到达位置 / 2 堵转 / 3 堵转转停

# ---- 参数配置寄存器 ----
REG_SAVE = 0x0300             # 写 1 保存参数到 Flash
REG_INIT_DIRECTION = 0x0301   # 0 打开(默认) / 1 关闭
REG_DEVICE_ID = 0x0302        # 从站地址，默认 1
REG_BAUDRATE = 0x0303         # 0..5 对应 115200/57600/38400/19200/9600/4800
REG_STOP_BITS = 0x0304        # 0 1位 / 1 2位
REG_PARITY = 0x0305           # 0 无校验 / 1 奇 / 2 偶
REG_IO_TEST = 0x0400          # IO 参数测试 1..4
REG_IO_MODE = 0x0402          # IO 模式开关 0 关闭 / 1 打开
REG_IO_PARAM_BASE = 0x0405    # 0x0405..0x0410 共 12 个字节，4 组 IO 参数
REG_ROTATE_STOP = 0x0502      # 写 1 停止旋转
REG_AUTO_INIT = 0x0504        # 上电自动初始化 0 关闭 / 1 打开
REG_ROTATE_STALL_STOP = 0x0505  # 旋转堵转停转 0 关闭 / 1 打开
REG_RESET_ROTATE = 0x0506     # 0x01 角度复位到 ±360 内 / 0xA5 转到 0° 并清零

BAUDRATE_CODES = {
    115200: 0,
    57600: 1,
    38400: 2,
    19200: 3,
    9600: 4,
    4800: 5,
}
CODE_TO_BAUDRATE = {v: k for k, v in BAUDRATE_CODES.items()}


class InitMode(IntEnum):
    BOTH = 0x01                 # 夹持与旋转同时回零（找单向位置）
    GRIPPER = 0x02              # 仅夹持回零（找单向位置）
    ROTATE = 0x03               # 仅旋转回零
    ROTATE_SINGLE_TURN = 0x0A   # 单圈旋转回零，不绕线
    RECALIBRATE = 0xA5          # 更换指尖后重新标定行程，需再写保存


class InitStatus(IntEnum):
    UNINITIALIZED = 0
    INITIALIZED = 1
    INITIALIZING = 2


class GripStatus(IntEnum):
    MOVING = 0
    ARRIVED = 1
    GRIPPED = 2
    DROPPED = 3


class ErrorCode(IntEnum):
    NONE = 0x00
    OVERHEAT = 0x04
    OVERLOAD = 0x08
    OVERSPEED = 0x11


class RotateInitStatus(IntEnum):
    UNINITIALIZED = 0
    INITIALIZED = 1
    INITIALIZING = 2


class RotateStatus(IntEnum):
    MOVING = 0
    ARRIVED = 1
    STALLED = 2
    STALL_STOPPED = 3
