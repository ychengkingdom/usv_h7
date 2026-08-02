#!/usr/bin/env python3
"""
对遇 (Head-on) 场景 Launch 文件

启动完整仿真环境:
  - Gazebo 世界 (open_water_head_on.sdf)
  - H-7 USV (h7_basic.urdf)
  - 目标船 (container_ship_100m.sdf)
  - 感知 Pipeline (LiDAR + Radar)
  - 控制 Pipeline (MPC Heading)
  - 场景监控

用法:
  ros2 launch usv_scenarios scenario_head_on_launch.py

  # Headless (CI):
  ros2 launch usv_scenarios scenario_head_on_launch.py headless:=true

  # 带 GUI (调试):
  ros2 launch usv_scenarios scenario_head_on_launch.py gui:=true
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    TimerAction,
    LogInfo,
    GroupAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # ── Launch 参数 ──
    headless = LaunchConfiguration('headless', default='true')
    gui = LaunchConfiguration('gui', default='false')

    declare_headless = DeclareLaunchArgument(
        'headless', default_value='true',
        description='Run Gazebo headless (no GUI)'
    )
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='false',
        description='Run with GUI (overrides headless)'
    )

    # ── 包路径 ──
    pkg_env = get_package_share_directory('usv_environment')
    pkg_scenarios = get_package_share_directory('usv_scenarios')
    pkg_perception = get_package_share_directory('usv_perception')
    pkg_control = get_package_share_directory('usv_control')

    world_file = os.path.join(pkg_env, 'worlds', 'open_water_head_on.sdf')
    usv_model_file = os.path.join(pkg_env, 'models', 'h7_basic.urdf')
    target_model_file = os.path.join(
        pkg_env, 'models', 'target_vessels', 'container_ship_100m.sdf'
    )

    # ── 1) Gazebo 世界 ──
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        condition=None,  # 总是启动
    )

    # ── 2) 等待 Gazebo 就绪 → 生成模型 ──
    spawn_usv = TimerAction(
        period=3.0,  # 等待 Gazebo 启动
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_usv_h7',
                arguments=[
                    '-name', 'h7_usv',
                    '-file', usv_model_file,
                    '-x', '0.0',
                    '-y', '-200.0',
                    '-z', '0.5',
                    '-Y', '0.0',  # yaw = 0° (北向)
                ],
                output='screen',
            ),
        ],
    )

    spawn_target = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_target_vessel',
                arguments=[
                    '-name', 'cargo_vessel_01',
                    '-file', target_model_file,
                    '-x', '0.0',
                    '-y', '300.0',
                    '-z', '0.5',
                    '-Y', '3.14159',  # yaw = 180° (南向)
                ],
                output='screen',
            ),
        ],
    )

    # ── 3) 感知 Pipeline ──
    perception_group = TimerAction(
        period=5.0,
        actions=[
            GroupAction([
                PushRosNamespace('usv'),

                # LiDAR 障碍物检测
                Node(
                    package='usv_perception',
                    executable='lidar_detector_node',
                    name='usv_perception_lidar_detector_node',
                    output='screen',
                    parameters=[
                        os.path.join(pkg_perception, 'config', 'lidar_detector_params.yaml'),
                    ],
                ),

                # 雷达 CFAR 目标提取
                Node(
                    package='usv_perception',
                    executable='radar_extractor_node',
                    name='usv_perception_radar_extractor_node',
                    output='screen',
                    parameters=[
                        os.path.join(pkg_perception, 'config', 'radar_extractor_params.yaml'),
                    ],
                ),
            ]),
        ],
    )

    # ── 4) 控制 Pipeline ──
    control_group = TimerAction(
        period=6.0,
        actions=[
            GroupAction([
                PushRosNamespace('usv'),

                Node(
                    package='usv_control',
                    executable='mpc_heading_controller_node',
                    name='usv_control_mpc_heading_node',
                    output='screen',
                    parameters=[
                        os.path.join(pkg_control, 'config', 'mpc_heading_params.yaml'),
                    ],
                ),
            ]),
        ],
    )

    # ── 5) 场景监控 ──
    scenario_monitor = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='usv_scenarios',
                executable='scenario_monitor_node',
                name='usv_scenario_monitor',
                output='screen',
                parameters=[
                    os.path.join(pkg_scenarios, 'config', 'head_on.yaml'),
                ],
            ),
        ],
    )

    # ── 6) ROS2 Bag 记录 ──
    bag_record = TimerAction(
        period=8.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'bag', 'record',
                    '-o', '/tmp/usv_head_on_scenario',
                    '/usv/navigation/state',
                    '/usv/perception/tracks',
                    '/usv/perception/lidar/obstacles',
                    '/usv/perception/radar/objects',
                    '/usv/control/rudder_cmd',
                    '/usv/control/thruster_cmd',
                    '/usv/control/diagnostics',
                    '/usv/mission/status',
                    '/usv/safety/events',
                ],
                output='screen',
            ),
        ],
    )

    # ── 7) 发送任务航点 (仿真启动后 10 秒) ──
    send_mission = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'topic', 'pub', '-1',
                    '/usv/mission/set_mission',
                    'usv_msgs/srv/SetMission',
                    # 航点: 向北 1000m
                    '{waypoints: [{latitude: 0.0, longitude: 0.0, target_speed: 20.0, action: 0}], check_feasibility: false}',
                ],
                output='screen',
            ),
        ],
    )

    # ── Launch ──
    return LaunchDescription([
        declare_headless,
        declare_gui,

        LogInfo(msg='=== H-7 Head-on Scenario ==='),
        LogInfo(msg=f'World: {world_file}'),
        LogInfo(msg='USV: (0, -200) heading 000° @ 20kn'),
        LogInfo(msg='Target: (0, 300) heading 180° @ 12kn'),

        gz_sim,
        spawn_usv,
        spawn_target,
        perception_group,
        control_group,
        scenario_monitor,
        bag_record,
        send_mission,
    ])
