# DH-RGI Python SDK

大寰 RGI 系列旋转平行电动夹爪的 Python SDK、命令行工具与 ROS 2 驱动。

- 协议：RS-485 半双工 / Modbus-RTU（115200 8N1，从站 ID 默认 1）
- 内容：`rgi_sdk/`（SDK 与 CLI）、`ros2/`（ROS 2 Humble 接口与节点）、`examples/`（使用示例）、`tests/`（单元测试与真机自测）
- 完整协议与操作整理：`doc/RGI-产品使用手册.md`（含原 UR 示教器 URCap 插件说明）
- 适用场景：PC / 工控机 / 机器人控制器通过 USB-RS485 直接控制夹爪

## 硬件连接

- 夹爪 `485_A`（绿）→ USB-RS485 模块 `T/R+`；`485_B`（蓝）→ `T/R-`；`24V`（红）→ 24V；`GND`（黑）→ 0V。
- USB-RS485 模块插入 PC 或控制柜 USB 口；半双工接线。
- 默认串口参数：**115200 8N1，从站 ID = 1**（可用 `scan` 或手册配置寄存器修改）。
- UR e 系列末端工具接口（TCI）因电流原因不支持 RGI，需走控制柜 USB-RS485。

## 安装

在仓库根目录执行：

```bash
python3 -m pip install -e .        # 安装后可用 `rgi` 命令；也可直接 python3 -m rgi_sdk
```

依赖仅 `pyserial>=3.5`；不装包也可在仓库根目录直接运行 `python3 -m rgi_sdk ...`。

## 命令行用法

```bash
# 扫描总线上的 RGI（默认 1..247，每地址 50ms 超时）
python3 -m rgi_sdk --port /dev/ttyUSB0 scan

# 查看状态（JSON：初始化/夹持/位置/旋转/错误）
python3 -m rgi_sdk --port /dev/ttyUSB0 --id 1 status

# 初始化（BOTH=夹持+旋转同时回零；首次或复位后必做）
python3 -m rgi_sdk --port /dev/ttyUSB0 init --mode both

# 夹持：位置单位千分比 0..1000；加 --percent 则按百分比解释
python3 -m rgi_sdk --port /dev/ttyUSB0 move 500 --force 50 --speed 50 --wait
python3 -m rgi_sdk --port /dev/ttyUSB0 move 50 --percent --wait
python3 -m rgi_sdk --port /dev/ttyUSB0 open --wait
python3 -m rgi_sdk --port /dev/ttyUSB0 close --wait

# 旋转：绝对角度 / 相对角度（单位度，顺时针为正）
python3 -m rgi_sdk --port /dev/ttyUSB0 rotate 180 --speed 30 --force 30 --wait
python3 -m rgi_sdk --port /dev/ttyUSB0 rotate-rel -90 --wait
python3 -m rgi_sdk --port /dev/ttyUSB0 rotate-stop
python3 -m rgi_sdk --port /dev/ttyUSB0 reset-rotate --mode multi_turn   # 软件复位到 ±360°
python3 -m rgi_sdk --port /dev/ttyUSB0 reset-rotate --mode home         # 实际转到 0°

# 原始寄存器读写（支持 0x 前缀）
python3 -m rgi_sdk --port /dev/ttyUSB0 read 0x0200
python3 -m rgi_sdk --port /dev/ttyUSB0 write 0x0300 1                  # 写保存

# 配置
python3 -m rgi_sdk --port /dev/ttyUSB0 save
python3 -m rgi_sdk --port /dev/ttyUSB0 set-auto-init on
python3 -m rgi_sdk --port /dev/ttyUSB0 set-stall-stop on
python3 -m rgi_sdk --port /dev/ttyUSB0 set-id 2 --save
python3 -m rgi_sdk --port /dev/ttyUSB0 set-baud 57600 --save
```

串口权限问题可把用户加入 `dialout` 组，或用环境变量 `RGI_PORT=/dev/ttyUSB0` 代替 `--port`。

## Python API

```python
from rgi_sdk import RGIGripper, InitMode, GripStatus

with RGIGripper(port="/dev/ttyUSB0", dev_id=1) as g:
    g.initialize_and_wait(InitMode.BOTH)          # 旋转夹爪先旋转回零再夹持回零
    status = g.move(500, force=50, speed=50, wait=True)
    print(status, g.get_grip_status(), g.get_position_permille(), g.get_angle())

    if g.move(0, force=60, speed=40, wait=True) == GripStatus.GRIPPED:
        print("夹住物体")

    g.rotate_to(90, speed=30, force=30, wait=True)
    g.rotate_relative(-45, wait=True)
    print(g.get_error())
```

常用方法：

| 方法 | 说明 |
|---|---|
| `initialize(mode)` / `initialize_and_wait(mode)` | 写 `0x0100`；`BOTH=0x01`, `GRIPPER=0x02`, `ROTATE=0x03`, `ROTATE_SINGLE_TURN=0x0A`, `RECALIBRATE=0xA5` |
| `recalibrate()` | 0xA5 重新标定行程并保存 |
| `set_force(pct)` / `set_speed(pct)` | 夹持力 20..100%，速度 1..100% |
| `set_position(permille)` / `set_position_percent(pct)` | 位置 0..1000‰（0.1% 分辨率） |
| `move(permille, force, speed, wait)` | 写力/速度后写位置触发运动；`wait=True` 等待结束 |
| `open()` / `close()` | 运动到 1000‰（张开）/ 0‰（闭合），已实机确认 |
| `rotate_to(angle, speed, force, wait)` | 绝对角度，顺时针为正；超出 ±32767° 自动处理高位 |
| `rotate_relative(angle, wait)` | 相对角度 -32768..32767° |
| `rotate_stop()` / `reset_rotate(mode)` | 停止 / 角度复位（`multi_turn` 或 `home`） |
| `get_*` | 初始化、夹持、位置、错误、旋转初始化、旋转状态、实时角度、设定角度 |
| `wait_for_move` / `wait_for_rotate` / `wait_until_gripped` | 轮询等待，超时抛 `RGITimeoutError` |
| `save()` / `set_auto_init` / `set_rotate_stall_stop` / `set_io_mode` 等 | 参数配置与保存 |

异常全部继承自 `RGIError`：

- `RGITimeoutError`：无响应 / 等待超时
- `RGIProtocolError`：CRC 或回显错误
- `RGIException`：设备 Modbus 异常码

读寄存器遇到超时/帧错误会自动重试（默认 `retries=2`，CLI 可用 `--retries` 调整）；设备返回的 Modbus 异常不重试；写操作不自动重试，避免重复触发动作。

## 寄存器摘要

| 地址 | 功能 | 取值/说明 |
|---|---|---|
| `0x0100` | 初始化 | `0x01` 夹持+旋转同时回零；`0x02` 仅夹持；`0x03` 仅旋转；`0x0A` 单圈旋转不绕线；`0xA5` 重新标定（需保存） |
| `0x0101` | 夹持力 | 20..100 % |
| `0x0103` | 位置 | 0..1000 ‰ |
| `0x0104` | 速度 | 1..100 % |
| `0x0105` | 绝对角度低位 | -32768..32767，写入即触发旋转 |
| `0x0106` | 绝对角度高位 | -160..160，低位溢出个数 `角度 = 低位 + 高位*32768`，勿随意写 |
| `0x0107` / `0x0108` | 旋转速度 / 旋转力 | 1..100 % / 20..100 % |
| `0x0109` | 相对角度 | -32768..32767，完成后自动归 0 |
| `0x0200` | 初始化状态 | 0 未初始化 / 1 成功 / 2 初始化中 |
| `0x0201` | 夹持状态 | 0 运动中 / 1 到达未夹到 / 2 夹住 / 3 掉落 |
| `0x0202` | 位置反馈 | 0..1000 ‰ |
| `0x0205` | 错误反馈 | 0 无 / 04 过热 / 08 过载 / 11 过速 |
| `0x0208` / `0x0209` | 旋转实时角度低/高位 | 同 `低位 + 高位*32768` |
| `0x020A` | 旋转初始化状态 | 0 未初始化 / 1 成功 / 2 初始化中 |
| `0x020B` | 旋转状态 | 0 运动中 / 1 到达 / 2 堵转 / 3 堵转转停 |
| `0x0300` | 写入保存 | 写 1 保存参数到 Flash |
| `0x0302` | 设备 ID | 1..247，默认 1 |
| `0x0303` | 波特率 | 0..5 = 115200/57600/38400/19200/9600/4800 |
| `0x0304` / `0x0305` | 停止位 / 校验位 | 0=1位/1=2位；0=无/1=奇/2=偶 |
| `0x0502` | 旋转停止 | 写 1 |
| `0x0504` | 上电自动初始化 | 0/1 |
| `0x0505` | 旋转堵转停转 | 0/1 |
| `0x0506` | 复位旋转角度 | `0x01` 软件复位到 ±360° 内；`0xA5` 转到 0° 并清零 |

## 注意事项

1. **初始化顺序**：手册要求先旋转初始化再夹持初始化，否则可能失败或异常；默认用 `InitMode.BOTH (0x01)` 最省事。初始化约 0.5–3 秒，完成前不要下发运动指令。
2. **参数修改需保存**：改设备 ID、波特率、校验位、自动初始化等后需写 `0x0300=1` 保存；波特率/校验/停止位变更需重新上电并按新参数重连。
3. **位置与旋转方向（已实机确认）**：位置 `0‰` 为闭合、`1000‰` 为张开；旋转正方向从正面看为顺时针（与手册一致）。
4. **绝对角度高位 `0x0106`**：手册注明无特殊情况勿写入；SDK 仅在目标超出 ±32767° 或此前写过非零高位时自动写高位，并在回到普通角度时清零高位，避免残留。
5. **相对旋转**：`0x0109` 动作完成后由设备自动清零，不要当作反馈角度读取。
6. **未封装的 IO 参数**：`0x0400/0x0402/0x0405~0x0410` 可用 `write_register()` 原始访问，SDK 未封装语义。

### 验证状态

已验证：

- **离线单元测试（27 项）**：手册示例帧 CRC、角度编码、假从站交互、读重试、异常/超时/CRC 错误、批量读 `read_registers`。
- **真机自测（`/dev/ttyUSB0`，115200 8N1，ID 1）14/14（含 `--with-object`）**：初始状态；开合端点与中间位置反馈（1000/500/0 与读回一致）；`--wait` 状态判定；夹物返回 `GRIPPED`（位置 460‰）；±90° 与 0° 绝对旋转；±30° 相对旋转；旋转中停止；`reset-rotate multi_turn`；错误 ID 超时与恢复；最终无报错。夹爪内有物体时闭合会在 488‰ 提前停住并报 `GRIPPED`。
- **CLI**：`move --percent`、`reset-rotate home`、错误 ID（exit 1）、非法参数（exit 2）、配置寄存器只读读取（ID=1、115200、初始方向 0、auto_init 0、stall_stop 0）；400 次连续读取（0 错误，平均 16ms）与 30 次开关串口循环。

尚未实机验证：

- 配置写入与 `save` 掉电保持
- 修改设备 ID / 波特率
- `recalibrate (0xA5)`
- IO 寄存器
- 超出 ±32767° 的高位 `0x0106`
- 异常错误码（过热 / 过载 / 过速）

## ROS 2 接口

`ros2/` 下提供 ROS 2 Humble 驱动包：`rgi_interfaces`（`GripStatus`/`GripCmd` 消息、服务与动作）和 `rgi_ros2`（`rgi_ros2_node` 驱动节点、mock 从站、launch 与 yaml）。

- 话题：`<ns>/state`（`GripStatus`，best_effort）、`<ns>/cmd`（`GripCmd`，目标去重 + 标志边沿触发）、`/diagnostics`
- 服务：`get_state`、`initialize`、`move`、`rotate`、`stop_rotate`、`reset_rotate`、`save`、`recalibrate`
- 动作：`move`、`rotate`（带反馈，rotate 取消时自动停止旋转）
- 参数：`port`、`dev_id`、`baudrate`、`parity`、`stop_bits`、`poll_rate_hz`、`stroke_m`、`mock`、`auto_initialize_on_start` 等

`rgi_ros2` 运行时依赖顶层 `rgi_sdk`（colcon 不管理该 Python 包），首次构建前先执行 `python3 -m pip install --user -e .`。

```bash
source /opt/ros/humble/setup.bash
cd ros2 && colcon build --symlink-install && source install/setup.bash

# 真机（默认命名空间 /rgi，话题 /rgi/state、/rgi/cmd）
ros2 launch rgi_ros2 rgi_node.launch.py port:=/dev/ttyUSB0 dev_id:=1 stroke_m:=0.05

# 无硬件 mock
ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/mock mock:=true stroke_m:=0.05
```

详细接口、字段语义与调试示例见 `ros2/README.md`。驱动层对 `RGIGripper` 的串口事务加了可重入锁（RS-485 半双工串行化），并新增 `read_registers(register, count)` 批量读以减少轮询/状态快照事务数。

ROS 2 验证状态：

- **离线 mock 集成测试**全部通过：状态话题、全部服务、动作与反馈、cmd 去重/边沿、断线重连、动作取消。
- **真机（`/dev/ttyUSB0`，ID 1）完整流程通过**：`state`/`cmd` 话题（`pos` 与旋转目标去重）、`get_state`/`move`/`rotate`/`stop_rotate`/`reset_rotate`/`recalibrate`（默认禁用拒绝）、`move`/`rotate` 动作（含 feedback 与取消自动停转）；`move` 500/0/1000‰、`rotate` 绝对 90°/相对 -30°/回 0° 反馈均与指令一致。

## 示例（`examples/`）

只调用 SDK 的演示脚本（不替代测试，运行会真实驱动夹爪，请确保无障碍物）：

```bash
python3 examples/status_reader.py --port /dev/ttyUSB0 --id 1   # 只读状态
python3 examples/grip_basic.py --port /dev/ttyUSB0 --id 1      # 初始化/开合/夹物检测
python3 examples/rotate_basic.py --port /dev/ttyUSB0 --id 1    # 绝对/相对旋转与回零
```

## 测试

```bash
# 离线单元测试（不需要硬件）
python3 -m unittest discover -s tests -v

# 真机自测（需要可访问的 /dev/ttyUSB0；加 --with-object 可测夹物判定）
python3 tests/hw_selftest.py --port /dev/ttyUSB0 --id 1 --out reports/hw_test_report.json
```

`tests/` 是回归测试与真机验收脚本（`test_rgi_sdk.py` 27 项断言、`hw_selftest.py` 14 项带报告），`examples/` 仅为使用示例，二者职责不同，均保留。
