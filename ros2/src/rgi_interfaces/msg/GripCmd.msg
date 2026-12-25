# RGI 夹爪命令（周期发布时节点内部会对目标去重、对标志位做 0->1 边沿触发）
std_msgs/Header header

uint16 init         # 0->1: 初始化 BOTH（0x0100=0x01，夹持+旋转同时回零）
uint16 homing       # 0->1: 回零，语义同 init=1
uint16 stop         # 0->1: 停止旋转（0x0502=1）；夹持运动无硬件停止
uint16 reset        # 0->1: 1=旋转角度软件复位到±360°（0x0506=0x01）
                    #        2=实际转到0°并清零（0x0506=0xA5）
uint16 mode         # 0=位置/力模式（默认）；其他值 RGI 不支持，忽略并告警

float64 pos         # 目标位置 m，范围 0..stroke_m（0=闭合，stroke_m=张开）
uint8 force_pct     # 夹持力 20..100 %；0 表示使用节点默认值
uint8 speed_pct     # 夹持速度 1..100 %；0 表示使用默认值

bool rotate_cmd         # true 时以下旋转字段生效；同一目标去重，重复触发需先置 false
int32 angle_deg         # 旋转目标角度，单位度（绝对可到 ±160*32768）
uint8 angle_mode        # 0=绝对角度（默认），1=相对角度（-32768..32767）
uint8 rotate_force_pct  # 20..100 %；0 使用默认值
uint8 rotate_speed_pct  # 1..100 %；0 使用默认值
