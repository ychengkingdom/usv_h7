#!/usr/bin/env python3
"""
雷达 CFAR 目标提取节点 Launch 文件

用法:
  ros2 launch usv_perception radar_extractor_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_perception')
    config_file = os.path.join(pkg_share, 'config', 'radar_extractor_params.yaml')

    radar_extractor_node = Node(
        package='usv_perception',
        executable='radar_extractor_node',
        name='usv_perception_radar_extractor_node',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        radar_extractor_node,
    ])
