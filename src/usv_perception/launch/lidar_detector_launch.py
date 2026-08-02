#!/usr/bin/env python3
"""
LiDAR 障碍物检测节点 Launch 文件

启动内容:
  - usv_perception_lidar_detector_node

用法:
  ros2 launch usv_perception lidar_detector_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_perception')
    config_file = os.path.join(pkg_share, 'config', 'lidar_detector_params.yaml')

    lidar_detector_node = Node(
        package='usv_perception',
        executable='lidar_detector_node',
        name='usv_perception_lidar_detector_node',
        output='screen',
        parameters=[config_file],
        remappings=[
            # 允许通过 remap 灵活配置输入/输出 topic
            # ('/usv/sensors/lidar/points', '/custom/lidar/topic'),
        ],
    )

    return LaunchDescription([
        lidar_detector_node,
    ])
