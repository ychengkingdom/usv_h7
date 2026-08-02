#!/usr/bin/env python3
"""
MPC 航向控制器 Launch 文件

用法:
  ros2 launch usv_control mpc_heading_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('usv_control')
    config_file = os.path.join(pkg_share, 'config', 'mpc_heading_params.yaml')

    mpc_heading_node = Node(
        package='usv_control',
        executable='mpc_heading_controller_node',
        name='usv_control_mpc_heading_node',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        mpc_heading_node,
    ])
