#!/bin/bash
# Run tests with proper ROS2 environment
set -e

source /opt/ros/humble/setup.bash
source /home/yc_ubuntu/usv_h7/install/setup.bash

cd /home/yc_ubuntu/usv_h7

echo "=== MPC heading tests ==="
python3 -m pytest src/usv_control/test/test_mpc_heading.py -v --tb=short 2>&1 | tail -25

echo ""
echo "=== Radar extractor tests ==="
python3 -m pytest src/usv_perception/test/test_radar_extractor.py -v --tb=short 2>&1 | tail -15

echo ""
echo "=== Global planner tests ==="
python3 -m pytest src/usv_planning/test/test_global_planner.py -v --tb=short 2>&1 | tail -15
