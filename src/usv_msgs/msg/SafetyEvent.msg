# 安全事件
# 发布节点: usv_safety_monitor_node
# 频率: 事件驱动 (状态变化时立即发布)
# ⚠️ 最高优先级消息

uint8 LEVEL_INFO=0                  # 信息
uint8 LEVEL_WARNING=1               # 警告（需关注）
uint8 LEVEL_CRITICAL=2              # 严重（需立即响应）
uint8 LEVEL_EMERGENCY=3             # 紧急（最高优先级）
uint8 level

uint8 CODE_GEOFENCE_BREACH=0        # 电子围栏越界
uint8 CODE_COMM_LOST=1              # 通信丢失
uint8 CODE_SENSOR_FAILURE=2         # 传感器失效
uint8 CODE_COLLISION_IMMINENT=3     # 碰撞即将发生
uint8 CODE_THRUSTER_FAILURE=4       # 推进器故障
uint8 CODE_LOW_BATTERY=5            # 低电量
uint8 CODE_LOW_FUEL=6               # 低燃油
uint8 CODE_MAN_OVERBOARD=7          # 人员落水检测
uint8 CODE_GNSS_LOST=8              # GNSS信号丢失
uint8 CODE_SYSTEM_OVERLOAD=9        # 系统过载
uint8 CODE_NAVIGATION_UNSAFE=10     # 航行不安全
uint8 code

string description                   # 事件描述
float64 timestamp_occurred           # 事件发生时刻 (Unix timestamp)
geometry_msgs/Point location        # 事件发生位置 (NED)

# 建议动作
uint8 ACTION_NONE=0
uint8 ACTION_SLOW_DOWN=1
uint8 ACTION_STOP=2
uint8 ACTION_RETURN_HOME=3
uint8 ACTION_ABORT_IMMEDIATE=4
uint8 ACTION_MANUAL_TAKEOVER=5
uint8 suggested_action
