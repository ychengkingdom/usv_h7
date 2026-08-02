# 舵角指令
# 发布节点: usv_control_mpc_heading_node
# 频率: 20 Hz
# ⚠️ 安全关键: 发布前必须通过数值合法性检查

std_msgs/Header header

# 舵角 [rad] (正值=右舵/右转)
float64 port_rudder_angle           # 左舵角
float64 starboard_rudder_angle      # 右舵角

# 控制模式
uint8 MODE_DIRECT_RUDDER=0          # 直接舵角控制
uint8 MODE_DIFFERENTIAL=1           # 舵角→差速映射
uint8 control_mode

# 舵速限制
float64 max_rudder_rate             # 允许的最大舵速 [rad/s]

# 紧急控制
bool emergency_stop                 # 立即停车
bool emergency_reverse              # 全速倒车
bool emergency_full_rudder          # 满舵 (紧急避让)
