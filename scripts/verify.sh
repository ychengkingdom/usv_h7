#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/yc_ubuntu/usv_h7/install/setup.bash

export PYTHONPATH=/home/yc_ubuntu/usv_h7/install/usv_control/lib/usv_control:/home/yc_ubuntu/usv_h7/install/usv_perception/lib/usv_perception:/home/yc_ubuntu/usv_h7/install/usv_planning/lib/usv_planning:$PYTHONPATH

echo "=== Import tests ==="
python3 -c "from usv_control.mpc_heading_controller_node import MPCHeadingControllerNode; print('MPC controller: OK')"
python3 -c "from usv_perception.lidar_detector_node import LidarDetectorNode; print('LiDAR detector: OK')"
python3 -c "from usv_perception.radar_extractor_node import RadarExtractorNode; print('Radar extractor: OK')"
python3 -c "from usv_planning.global_planner_node import GlobalPlannerNode; print('Global planner: OK')"
python3 -c "from usv_planning.safety_monitor_node import SafetyMonitorNode; print('Safety monitor: OK')"
python3 -c "from usv_control.speed_controller_node import SpeedControllerNode; print('Speed controller: OK')"
python3 -c "from usv_perception.fusion_node import MaritimeTrackUKF; print('Fusion UKF: OK')"

echo ""
echo "=== MPC heading tests ==="
cd /home/yc_ubuntu/usv_h7
python3 -m pytest src/usv_control/test/test_mpc_heading.py -v --tb=short 2>&1 | tail -25

echo ""
echo "=== Radar extractor tests ==="
python3 -m pytest src/usv_perception/test/test_radar_extractor.py -v --tb=short 2>&1 | tail -15
