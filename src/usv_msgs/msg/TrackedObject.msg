# 水面被跟踪目标 (TrackedObject)
# 发布节点: usv_perception_fusion_node
# 频率: 10 Hz

# 目标ID (唯一标识，跨帧稳定)
uint32 id

# 目标类型
uint8 TYPE_UNKNOWN=0
uint8 TYPE_CARGO_SHIP=1      # 货船 (>50m)
uint8 TYPE_FISHING_VESSEL=2  # 渔船
uint8 TYPE_SMALL_BOAT=3      # 小艇 (<20m)
uint8 TYPE_BUOY=4             # 浮标/航标
uint8 TYPE_LAND=5             # 陆地/固定结构
uint8 TYPE_WAVE_CLUTTER=6    # 波浪杂波（虚警）
uint8 object_type

# 运动状态 (NED坐标系, 原点为USV当前位置)
geometry_msgs/Point position     # 位置 [m] (N, E, D)
geometry_msgs/Vector3 velocity   # 速度 [m/s] (N, E, D) — COG/SOG
float64 heading                   # 艏向 [rad] (0=North, CW)
float64 speed                     # 合速度 [m/s]

# 尺寸估计
float64 length                    # 目标长度 [m]
float64 width                     # 目标宽度 [m]

# 跟踪置信度 [0.0, 1.0]
float64 confidence

# COLREGS相关
uint8 COLREGS_NONE=0
uint8 COLREGS_POWER_DRIVEN=1       # 机动船
uint8 COLREGS_RESTRICTED=2         # 操纵能力受限
uint8 COLREGS_FISHING=3            # 正在捕鱼
uint8 COLREGS_NOT_UNDER_COMMAND=4  # 失控
uint8 COLREGS_CONSTRAINED_BY_DRAFT=5 # 限于吃水
uint8 colregs_status

# CPA/TCPA (最近会遇点/时间) — 避碰关键参数
float64 cpa_distance               # CPA距离 [m] ⚠️ 安全阈值≥50m
float64 tcpa_time                  # TCPA时间 [s] ⚠️ 危险阈值<60s

# 碰撞风险评估
uint8 RISK_NONE=0
uint8 RISK_LOW=1
uint8 RISK_MEDIUM=2
uint8 RISK_HIGH=3
uint8 RISK_IMMEDIATE=4
uint8 collision_risk
