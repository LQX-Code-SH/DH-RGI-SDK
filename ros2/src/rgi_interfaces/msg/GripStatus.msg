# RGI 夹爪状态（与 RGI 手册 0x0200~0x020B 寄存器对应）
std_msgs/Header header

uint16 init_state          # 0x0200: 0 未初始化 / 1 初始化成功 / 2 初始化中
uint16 grip_state          # 0x0201: 0 运动中 / 1 到位 / 2 夹持中 / 3 掉落
uint16 error_code          # 0x0205: 0 无 / 4 过热 / 8 过载 / 17(0x11) 过速
uint16 homed               # 1 = 已回零（由 init_state == 1 派生）

uint16 rotate_init_state   # 0x020A: 0 未初始化 / 1 初始化成功 / 2 初始化中
uint16 rotate_state        # 0x020B: 0 运动中 / 1 到达 / 2 堵转 / 3 堵转转停

uint16 position_permille   # 0x0202: 0..1000（0=闭合，1000=张开）
int32 angle_deg            # 0x0208/0x0209: 低位 + 高位*32768，单位度，顺时针为正

float64 pos                # 单位 m = position_permille/1000*stroke_m；未配置 stroke_m 时为 NaN
float64 vel                # RGI 无速度反馈，恒为 NaN（与参考接口字段对齐）
float64 cur                # RGI 无电流反馈，恒为 NaN（与参考接口字段对齐）
