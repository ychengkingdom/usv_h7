# 控制诊断信息
# 发布节点: usv_control_diagnostics_node
# 频率: 5 Hz

std_msgs/Header header

# 控制指令
float64 commanded_surge            # 指令纵荡力 [N]
float64 commanded_yaw_moment       # 指令艏摇力矩 [Nm]
float64 actual_port_thrust         # 实际左推进器推力
float64 actual_starboard_thrust    # 实际右推进器推力

# 控制器状态
float64 tracking_error_surge       # 纵荡跟踪误差 [m/s]
float64 tracking_error_sway        # 横荡跟踪误差 [m/s]
float64 tracking_error_yaw         # 艏摇跟踪误差 [rad]
float64 tracking_error_cross_track # 横向偏差 [m] (cross-track error)

# 求解器状态
uint8 SOLVER_OK=0
uint8 SOLVER_ITERATION_LIMIT=1
uint8 SOLVER_INFEASIBLE=2
uint8 SOLVER_TIMEOUT=3
uint8 SOLVER_NUMERICAL_ERROR=4
uint8 solver_status
float64 solver_time_ms             # 求解耗时 [ms]
uint32 solver_iterations           # 迭代次数

# 激活状态
bool controller_active             # 控制器是否激活
bool thruster_saturation           # 推进器是否饱和 (指令>物理极限)
bool in_safe_mode                  # 是否处于安全模式
