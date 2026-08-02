# AIS (船舶自动识别系统) 报文
# 发布节点: usv_sensors_ais_receiver_node
# 频率: 事件驱动 (收到AIS报文时)

uint32 mmsi                        # 水上移动通信业务标识码

# 位置
float64 latitude                   # [deg]
float64 longitude                  # [deg]

# 运动
float64 sog                        # 对地速度 [knots]
float64 cog                        # 对地航向 [deg] (0=North)
float64 hdg                        # 艏向 [deg]
float64 rot                        # 转向率 [deg/min]

# 船舶信息
string vessel_name                 # 船名
uint8 vessel_type                  # AIS船舶类型编号
uint32 length                      # 船长 [dm]
uint32 width                       # 船宽 [dm]
float64 draught                    # 吃水 [dm]

# 航行状态
uint8 STATUS_UNDER_WAY=0
uint8 STATUS_AT_ANCHOR=1
uint8 STATUS_NOT_UNDER_COMMAND=2
uint8 STATUS_RESTRICTED=3
uint8 STATUS_CONSTRAINED_BY_DRAFT=4
uint8 STATUS_MOORED=5
uint8 STATUS_AGROUND=6
uint8 STATUS_FISHING=7
uint8 nav_status

# 目标
string destination                 # 目的港
uint32 eta_month
uint32 eta_day
uint32 eta_hour
uint32 eta_minute

# 消息质量
uint8 position_accuracy            # 0=低(>10m), 1=高(<10m)
uint32 timestamp_received          # Unix接收时刻
