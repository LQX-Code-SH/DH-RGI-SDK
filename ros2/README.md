# RGI ROS 2 驱动包

ROS 2 Humble 下的 RGI 夹爪驱动节点，基于仓库根目录的 `rgi_sdk`（RS-485 / Modbus-RTU）。包含两个包：

- `rgi_interfaces`：`GripStatus` / `GripCmd` 消息、服务与动作定义
- `rgi_ros2`：驱动节点 `rgi_ros2_node`、mock 从站、launch 与配置

## 构建与运行

先安装 Python SDK（仅首次）：

```bash
cd /data/work/DH-RGD/DH-RGI-SDK
python3 -m pip install --user -e .
```

构建工作区：

```bash
source /opt/ros/humble/setup.bash
cd /data/work/DH-RGD/DH-RGI-SDK/ros2
colcon build --symlink-install
source install/setup.bash
```

启动节点（默认命名空间 `/rgi`，即话题 `/rgi/state`、`/rgi/cmd`，服务 `/rgi/get_state` 等）：

```bash
# 真机（默认 /dev/ttyUSB0, ID=1, 115200 8N1）
ros2 launch rgi_ros2 rgi_node.launch.py port:=/dev/ttyUSB0 dev_id:=1 stroke_m:=0.05

# 左右夹爪（各用一个串口/命名空间）
ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/left_grip port:=/dev/ttyUSB0 stroke_m:=0.05
ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/right_grip port:=/dev/ttyUSB1 stroke_m:=0.05

# 无硬件 mock 演示/测试
ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/mock mock:=true stroke_m:=0.05

# 使用参数文件直接运行
ros2 run rgi_ros2 rgi_ros2_node --ros-args \
  -r __ns:=/rgi --params-file src/rgi_ros2/config/rgi.yaml
```

> 需要与 PGC 参考话题同名时，可传 `namespace:=/ecat/left_grip` 等，话题即 `/ecat/left_grip/state`、`/ecat/left_grip/cmd`；消息类型仍是 `rgi_interfaces/msg/GripStatus`、`rgi_interfaces/msg/GripCmd`。

## 接口一览

所有话题/服务/动作均位于节点命名空间下（相对名）。

### 话题

| 话题 | 类型 | QoS | 说明 |
|---|---|---|---|
| `state` | `rgi_interfaces/msg/GripStatus` | best_effort, depth 10 | 周期发布（默认 10 Hz），字段来自 0x0200~0x020B |
| `cmd` | `rgi_interfaces/msg/GripCmd` | best_effort, depth 10 | 目标/命令话题，支持周期重复发布（内部去重 + 标志边沿触发） |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | reliable | 1 Hz 连接/状态/错误诊断 |

`GripStatus` 字段：`init_state(0x0200)`、`grip_state(0x0201)`、`error_code(0x0205)`、`homed(init_state==1)`、`rotate_init_state(0x020A)`、`rotate_state(0x020B)`、`position_permille(0x0202)`、`angle_deg(低位+高位*32768)`、`pos(m = permille/1000*stroke_m，未配置 stroke_m 时为 NaN)`、`vel/cur`（RGI 无反馈，恒为 NaN）。

`GripCmd` 字段：

- `init` / `homing`：0→1 边沿触发初始化 BOTH（0x0100=0x01）
- `stop`：0→1 边沿触发停止旋转（0x0502=1）；夹持运动无硬件停止
- `reset`：0→1 触发的值 1=软件复位到 ±360°内（0x0506=0x01），2=转到 0° 并清零（0x0506=0xA5）
- `mode`：仅支持 0（位置/力模式）
- `pos`：目标位置（m），范围 `0..stroke_m`（0=闭合，stroke_m=张开）；`pos=NaN` 表示不改变夹持目标（仅控制旋转/标志位时使用）
- `force_pct`（20..100，0=默认）、`speed_pct`（1..100，0=默认）
- `rotate_cmd=true` 时生效：`angle_deg`、`angle_mode`（0 绝对 / 1 相对）、`rotate_force_pct`、`rotate_speed_pct`

**cmd 去重/边沿规则**：相同夹持/旋转目标重复发布不会重复写串口；`init/homing/stop/reset` 只在 0→1（reset 为值变化）时执行一次，需拉回 0 才能再次触发；`rotate_cmd=false` 会清空旋转目标去重状态，再置 true 可重发同一角度。`stop` 边沿不等待命令锁，在动作或等待类服务执行期间也能立即停止旋转；停止后保留旋转目标去重缓存（同一目标不会自动重启，需改变目标或 `rotate_cmd=false` 后再置 true）。`init/homing/reset` 若遇命令锁被占用会挂起，待后续 cmd 消息（命令空闲时）执行，不会丢失；`reset` 执行后会清空旋转目标去重状态，便于周期 cmd 重新下发同一角度；`init/homing` 执行后也会清空夹持/旋转目标缓存。夹持目标需在 `stroke_m > 0` 时生效，且设备需先完成初始化（未初始化时目标会被忽略，周期 cmd 在初始化后自动重试）。

### 服务

| 服务 | 类型 | 说明 |
|---|---|---|
| `get_state` | `GetState.srv` | 立即读寄存器返回 `GripStatus` |
| `initialize` | `Initialize.srv` | `mode`: 0/1=BOTH、2=GRIPPER、3=ROTATE、10=ROTATE_SINGLE_TURN、165=RECALIBRATE（需 `allow_recalibrate`，总是等待完成并自动保存）；`wait` 可等待完成 |
| `move` | `Move.srv` | 位置(‰) + 力/速度(%)，`wait` 等待到位；`wait=true` 时夹持掉落（`grip_state=3`）返回 `success=false` |
| `rotate` | `Rotate.srv` | 绝对/相对角度，`wait` 等待到位；`wait=true` 时堵转（`rotate_state=2/3`）返回 `success=false` |
| `stop_rotate` | `StopRotate.srv` | 立即停止旋转（不等待命令锁，动作/等待中服务执行期间也可调用） |
| `reset_rotate` | `ResetRotate.srv` | `mode=1` 软件复位，`mode=2` 实际回 0° |
| `save` | `Save.srv` | 写 0x0300 保存参数到 Flash |
| `recalibrate` | `Recalibrate.srv` | 重新标定（0xA5），默认禁用 |

### 动作

| 动作 | 类型 | 说明 |
|---|---|---|
| `move` | `Move.action` | 夹持闭环：goal `position_permille/force_pct/speed_pct`；feedback `position_permille/grip_state`；result `success/grip_state/position_permille/error_code/message`。取消仅结束等待（RGI 无夹持停止寄存器）；掉落（`grip_state=3`）时 `success=false` 且动作 `ABORTED` |
| `rotate` | `Rotate.action` | 旋转闭环：goal `angle_mode/angle_deg/force_pct/speed_pct`；feedback `angle_deg/rotate_state`；result `success/rotate_state/angle_deg/error_code/message`。取消时自动下发停止旋转（0x0502=1）；堵转（`rotate_state=2/3`）时 `success=false` 且动作 `ABORTED` |

> `success=false` 时状态字段仍填入当前 `grip_state`/`position_permille`/`rotate_state`/`angle_deg`/`error_code`，上层应结合字段区分掉落/堵转/超时/取消。`wait=false` 的服务仅表示命令已受理并下发。

### 参数（`config/rgi.yaml`）

`port`(/dev/ttyUSB0)、`dev_id`(1，1..247)、`baudrate`(115200)、`parity`(none)、`stop_bits`(1/2)、`timeout`(0.2，>0)、`retries`(2，>=0)、`poll_rate_hz`(10.0)、`stroke_m`(0.0，单位 m)、`frame_id`(rgi)、`auto_initialize_on_start`(false，启动/重连后自动初始化，失败或超时按 `init_timeout_s` 重试)、`default_force_pct`(50)、`default_speed_pct`(50)、`default_rotate_force_pct`(30)、`default_rotate_speed_pct`(30)、`motion_timeout_s`(30.0)、`rotate_timeout_s`(30.0)、`init_timeout_s`(10.0)、`cmd_timeout_s`(0.0，>0 时 cmd 话题断流超时自动停止旋转)、`reconnect_interval_s`(1.0)、`allow_recalibrate`(false)、`mock`(false)。参数越界会在节点启动时直接报错。

`/diagnostics` 状态项包含 `connected/port/dev_id/init_state/grip_state/rotate_init_state/rotate_state/error_code/position_permille/angle_deg/poll_failures/last_poll_error`；连续 3 次轮询失败会关闭串口并标记 `communication error (reconnecting): ...`，重连成功后恢复 `ok`。

Mock 从站（`mock:=true`）支持 `simulate_drop`（夹持结束报 DROPPED）、`simulate_stall`（旋转结束报 STALLED）与 `force_exception=(function, code)`（返回 Modbus 异常帧）故障注入，以及 `0x0506=0x01` 软件复位将累计角度折算到 ±360° 内、`0xA5` 实际归零。

## 调试命令示例

```bash
# 状态话题
ros2 topic echo /rgi/state

# 读取状态服务
ros2 service call /rgi/get_state rgi_interfaces/srv/GetState "{}"

# 初始化（等待完成）
ros2 service call /rgi/initialize rgi_interfaces/srv/Initialize "{mode: 1, wait: true}"

# 夹持服务（500‰，力 50%，速度 50%，等待到位）
ros2 service call /rgi/move rgi_interfaces/srv/Move "{position_permille: 500, force_pct: 50, speed_pct: 50, wait: true}"

# 旋转服务（绝对 90°，等待）
ros2 service call /rgi/rotate rgi_interfaces/srv/Rotate "{angle_mode: 0, angle_deg: 90, force_pct: 30, speed_pct: 30, wait: true}"

# 动作
ros2 action send_goal /rgi/move rgi_interfaces/action/Move "{position_permille: 1000, force_pct: 50, speed_pct: 50}" --feedback
ros2 action send_goal /rgi/rotate rgi_interfaces/action/Rotate "{angle_mode: 1, angle_deg: -30, force_pct: 30, speed_pct: 30}" --feedback

# cmd 话题（目标状态；需先配置 stroke_m 才能用 pos）
ros2 topic pub --once /rgi/cmd rgi_interfaces/msg/GripCmd \
  "{pos: 0.01, force_pct: 50, speed_pct: 50, rotate_cmd: false}"
```

## 测试

```bash
source /opt/ros/humble/setup.bash
source /data/work/DH-RGD/DH-RGI-SDK/ros2/install/setup.bash

# 驱动/mock 单元测试
python3 -m unittest ros2/src/rgi_ros2/test/test_driver_mock.py -v

# 节点集成测试（mock）：状态话题、全部服务、动作与反馈、cmd 去重/边沿、断线重连、动作取消
python3 -m unittest ros2/src/rgi_ros2/test/test_node_integration.py -v
```

注意：同时只能有一个进程打开 `/dev/ttyUSB0`，真机运行时不要同时运行 CLI 或第二个节点。

## 注意事项

- 需要先 `initialize`（BOTH）完成初始化后才能 `move` / `rotate`；未初始化时服务和动作返回失败，cmd 话题目标被忽略并限频告警。
- `rotate` 要求旋转已初始化，`move` 要求夹持已初始化（均以 `initialize` 状态为准）。
- 配置参数仅在节点内生效；持久化使用 `save` 服务（写 0x0300）。
- `recalibrate` 默认禁用，需 `allow_recalibrate:=true`。
