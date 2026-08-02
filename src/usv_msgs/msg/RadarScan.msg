# 航海雷达扫描帧
# 发布节点: usv_sensors_radar_sim_node / usv_perception_radar_driver_node
# 频率: 24 RPM = 0.4 Hz (完整扫描)

std_msgs/Header header

# 雷达参数
float64 range_max                  # 最大探测距离 [m] (典型: 24NM=44448m)
float64 range_resolution           # 距离分辨率 [m]
float64 bearing_resolution         # 方位分辨率 [rad]

# 扫描数据 (极坐标: 距离×方位)
# data[i][j] = 回波强度 [dB] at range[i], bearing[j]
float64[] ranges                   # 距离 bin 数组 [m]
float64[] bearings                 # 方位 bin 数组 [rad] (0=船艏方向)
float64[] intensities              # 回波强度 [dB] (行优先: ranges×bearings)
uint32 range_count
uint32 bearing_count

# 海况信息
uint8 sea_state                    # 海况等级 (0-6)
float64 sea_clutter_threshold      # 当前海杂波阈值 [dB]
