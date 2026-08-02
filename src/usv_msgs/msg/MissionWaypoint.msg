# 任务航点
# 用于: usv_planning_global_planner 输入 & 输出

float64 latitude                    # 纬度 [deg] (WGS84)
float64 longitude                   # 经度 [deg] (WGS84)
float64 target_speed                # 目标航速 [knots]

# 航点属性
uint8 ACTION_PASS_THROUGH=0         # 通过（不减速）
uint8 ACTION_LOITER=1               # 盘旋等待
uint8 ACTION_STATION_KEEP=2         # 定点保持
uint8 ACTION_END_MISSION=3          # 任务结束
uint8 action

float64 loiter_radius               # 盘旋半径 [m] (仅ACTION_LOITER)
float64 station_keep_duration       # 定点保持时长 [s] (仅ACTION_STATION_KEEP)

# 到达容差
float64 arrival_radius              # 到达判定半径 [m] (默认10m)
