# 雷达提取的目标 (单个)
# 发布节点: usv_perception_radar_extractor_node (CFAR检测后)

uint32 id
float64 range                      # 距离 [m]
float64 bearing                    # 方位 [rad] (相对船艏)
float64 intensity                  # 回波强度 [dB]
float64 range_spread               # 距离扩展 [m] (目标尺寸估计)
float64 bearing_spread             # 方位扩展 [rad]
bool is_moving                     # 是否在运动 (基于多普勒/帧间关联)
