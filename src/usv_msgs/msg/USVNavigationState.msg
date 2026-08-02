# USV导航状态
# 发布节点: usv_navigation_filter_node
# 频率: 50 Hz

std_msgs/Header header              # timestamp=状态时刻, frame_id=usv/base_link

# 位姿 (NED坐标系)
geometry_msgs/Pose pose             # position=NED位置[m], orientation=姿态四元数

# 速度 [m/s] (船体坐标系: u=纵荡, v=横荡, w=垂荡)
float64 surge                       # 纵向速度 (前向为正)
float64 sway                        # 横向速度 (右舷为正)
float64 heave                       # 垂向速度

# 角速度 [rad/s] (船体坐标系: p=横摇, q=纵摇, r=艏摇)
float64 roll_rate                   # p
float64 pitch_rate                  # q
float64 yaw_rate                    # r

# 全局速度 (NED)
float64 sog                         # 对地速度 [m/s] (Speed Over Ground)
float64 cog                         # 对地航向 [rad] (Course Over Ground, 0=North)
float64 hdg                         # 艏向 [rad] (Heading)

# 导航状态质量
float64 position_covariance[9]      # 位置协方差矩阵 (3x3, row-major)
float64 velocity_covariance[9]      # 速度协方差矩阵 (3x3)

# GNSS状态
uint8 GNSS_FIX_NONE=0
uint8 GNSS_FIX_2D=1
uint8 GNSS_FIX_3D=2
uint8 GNSS_FIX_RTK_FLOAT=3
uint8 GNSS_FIX_RTK_FIXED=4
uint8 gnss_fix_type
uint8 gnss_satellite_count
