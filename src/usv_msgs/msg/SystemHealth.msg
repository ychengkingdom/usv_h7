# 系统健康状态
# 发布节点: usv_system_health_monitor
# 频率: 1 Hz

std_msgs/Header header

# 计算资源
float64 cpu_usage                  # CPU使用率 [0.0, 1.0]
float64 memory_usage               # 内存使用率 [0.0, 1.0]
float64 disk_usage                 # 磁盘使用率 [0.0, 1.0]
float64 gpu_temperature            # GPU温度 [°C]

# 电源
float64 battery_voltage            # 电池电压 [V]
float64 battery_current            # 电池电流 [A]
float64 battery_soc                # 电池电量 [%]
float64 estimated_runtime_min      # 预估剩余运行时间 [min]

# 通信
float64 link_quality               # 通信链路质量 [0.0, 1.0]
float64 link_latency_ms            # 通信延迟 [ms]
bool comm_link_ok                  # 通信链路正常

# 传感器健康 (位掩码)
uint32 SENSOR_LIDAR=1
uint32 SENSOR_RADAR=2
uint32 SENSOR_CAMERA_FRONT=4
uint32 SENSOR_CAMERA_SIDE=8
uint32 SENSOR_GNSS=16
uint32 SENSOR_IMU=32
uint32 SENSOR_AIS=64
uint32 sensors_healthy             # 位掩码: 1=正常, 0=异常

# 系统状态
uint8 SYSTEM_OK=0
uint8 SYSTEM_DEGRADED=1            # 降级运行 (部分传感器失效)
uint8 SYSTEM_CRITICAL=2            # 严重 (需立即干预)
uint8 system_status
