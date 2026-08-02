# 任务执行状态
# 发布节点: usv_planning_global_planner
# 频率: 1 Hz (状态变化时发布)

uint8 STATUS_IDLE=0                 # 空闲（无任务）
uint8 STATUS_EN_ROUTE=1             # 航行中
uint8 STATUS_LOITERING=2            # 盘旋等待
uint8 STATUS_STATION_KEEPING=3      # 定点保持
uint8 STATUS_AVOIDING=4             # 避碰机动中
uint8 STATUS_RETURNING=5            # 返航中
uint8 STATUS_ABORTED=6              # 任务中止
uint8 STATUS_COMPLETED=7            # 任务完成
uint8 status

uint32 current_waypoint_index       # 当前目标航点索引
uint32 total_waypoints              # 总航点数
float64 distance_to_next_wp         # 到下一航点距离 [m]
float64 estimated_time_remaining    # 预计剩余时间 [s]
float64 mission_progress            # 任务进度 [0.0, 1.0]

string status_message               # 人类可读的状态描述 (如 "避碰: 让路给对遇货船")
