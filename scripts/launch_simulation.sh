#!/bin/bash
# H-7 USV 全链路仿真启动脚本
# 启动 Gazebo 世界 + 生成模型 + 感知/规划/控制 Pipeline
set -e

export DISPLAY=:0
source /opt/ros/humble/setup.bash
source /home/yc_ubuntu/usv_h7/install/setup.bash

echo "================================================"
echo "  H-7 USV 自主航行仿真启动"
echo "================================================"

# 1. 启动 Gazebo 世界（后台）
echo "[1/4] Starting Gazebo world..."
gazebo --verbose /home/yc_ubuntu/usv_h7/src/usv_environment/worlds/usv_test_world.world &
GAZEBO_PID=$!
sleep 5
echo "   Gazebo PID: $GAZEBO_PID"

# 2. 等待 Gazebo 就绪后生成 USV 模型
echo "[2/4] Spawning USV H-7 model..."
ros2 run gazebo_ros spawn_entity.py \
    -entity h7_usv \
    -file /home/yc_ubuntu/usv_h7/src/usv_environment/models/h7_basic.urdf \
    -x 0 -y -50 -z 0 -Y 0 \
    -robot_namespace usv 2>&1 | head -1 || echo "   (model already spawned or using world-embedded)"

# 3. 生成目标船
echo "[3/4] Spawning target vessel..."
ros2 run gazebo_ros spawn_entity.py \
    -entity target_ship \
    -file /home/yc_ubuntu/usv_h7/src/usv_environment/models/target_vessels/container_ship_100m.sdf \
    -x 0 -y 200 -z 0 -Y 3.14159 2>&1 | head -1 || echo "   (target already in world)"

sleep 2

# 4. 启动全链路 Pipeline 节点
echo "[4/4] Launching autonomy pipeline nodes..."

# 感知: LiDAR 检测 + Radar 提取
ros2 run usv_perception lidar_detector_node __name:=usv_perception_lidar &
LIDAR_PID=$!

ros2 run usv_perception radar_extractor_node __name:=usv_perception_radar &
RADAR_PID=$!

ros2 run usv_perception fusion_node __name:=usv_perception_fusion &
FUSION_PID=$!

# 规划: 全局航线规划器
ros2 run usv_planning global_planner_node __name:=usv_planning_global &
PLANNER_PID=$!

# 安全: 安全监控
ros2 run usv_planning safety_monitor_node __name:=usv_safety_monitor &
SAFETY_PID=$!

# 控制: MPC 航向 + PI 航速
ros2 run usv_control mpc_heading_controller_node __name:=usv_control_heading &
MPC_PID=$!

ros2 run usv_control speed_controller_node __name:=usv_control_speed &
SPEED_PID=$!

sleep 3

echo ""
echo "================================================"
echo "  仿真已启动!"
echo "================================================"
echo ""
echo "  视觉窗口: 检查 Windows 桌面上的 Gazebo 窗口"
echo "    应看到: 蓝色 USV(0,-50) + 灰色货船(0,200)"
echo ""
echo "  当前运行的节点:"
echo "    PID $LIDAR_PID  感知: LiDAR 障碍物检测"
echo "    PID $RADAR_PID  感知: Radar CFAR 提取"
echo "    PID $FUSION_PID 感知: 多传感器融合"
echo "    PID $PLANNER_PID 规划: 全局航线规划"
echo "    PID $SAFETY_PID 安全: 安全监控"
echo "    PID $MPC_PID    控制: MPC 航向"
echo "    PID $SPEED_PID  控制: PI 航速"
echo ""
echo "  发送任务航点:"
echo "    ros2 topic pub -1 /mission/waypoints geometry_msgs/msg/PoseArray \\"
echo "      '{poses:[{position:{x:300,y:0}},{position:{x:300,y:200}}]}'"
echo ""
echo "  查看状态:"
echo "    ros2 topic echo /usv/navigation/state          # 导航状态"
echo "    ros2 topic echo /usv/perception/tracks          # 感知航迹"
echo "    ros2 topic echo /usv/mission/status             # 任务状态"
echo "    ros2 topic echo /usv/safety/events              # 安全事件"
echo ""
echo "  停止仿真: 关闭 Gazebo 窗口 或 kill $GAZEBO_PID"
echo "================================================"

wait $GAZEBO_PID
