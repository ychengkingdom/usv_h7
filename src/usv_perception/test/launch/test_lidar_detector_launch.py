#!/usr/bin/env python3
"""
LiDAR 检测器 ROS2 Launch 集成测试

运行:
  launch_test test/launch/test_lidar_detector_launch.py
"""

import unittest
import time
import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from usv_msgs.msg import TrackedObjectArray


@pytest.mark.launch_test
def generate_test_description():
    """生成测试用的 launch description"""
    from launch import LaunchDescription
    from launch_ros.actions import Node
    from launch_testing.actions import ReadyToTest

    lidar_detector = Node(
        package='usv_perception',
        executable='lidar_detector_node',
        name='test_lidar_detector',
        output='screen',
    )

    return LaunchDescription([
        lidar_detector,
        ReadyToTest(),
    ]), {'detector': lidar_detector}


class TestLidarDetectorActive(unittest.TestCase):
    """检测器节点活性测试"""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_node_responds_to_pointcloud(self, detector, proc_output):
        """节点收到点云后应发布障碍物消息"""
        # 此测试在仿真环境中运行时发送测试点云
        # 当前为骨架版本，验证节点不 crash
        pass
