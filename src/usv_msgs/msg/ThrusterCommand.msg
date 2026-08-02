# 推进器指令
# 发布节点: usv_control_thrust_allocator_node
# 频率: 20 Hz
# ⚠️ 安全关键: 发布前必须验证数值合法性

std_msgs/Header header              # timestamp=指令时刻

# 双推进器推力指令 [-1.0, 1.0]  — 负值=倒车, 0=空挡, 1=全推力
float64 port_thrust                 # 左推进器
float64 starboard_thrust            # 右推进器

# 舵角指令 [rad] — 仅舵/喷泵转向模式使用
float64 port_rudder_angle           # 左舵角 (正值=右转)
float64 starboard_rudder_angle      # 右舵角 (正值=右转)

# 控制模式
uint8 MODE_INDEPENDENT=0            # 独立推力控制 (差速转向)
uint8 MODE_DIFFERENTIAL=1           # 差速转向 (自动分配)
uint8 MODE_DIRECT_RUDDER=2          # 直接舵控
uint8 control_mode

# 紧急控制
bool emergency_stop                  # true=立即停车(最高优先级)
bool emergency_reverse               # true=全速倒车
