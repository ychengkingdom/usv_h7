#!/usr/bin/env python3
"""
场景批量运行器

功能:
  - 从 YAML 配置加载场景
  - 启动 Gazebo + ROS2 节点
  - 监控场景执行 (避碰合规、安全距离、超时)
  - 记录 ROS2 Bag
  - 生成评估报告 (JSON)

用法:
  # 运行单个场景
  ros2 run usv_scenarios scenario_runner --scenario head_on

  # 批量运行
  ros2 run usv_scenarios scenario_runner --scenario-dir config/ --batch

  # Headless 模式 (CI)
  ros2 run usv_scenarios scenario_runner --scenario head_on --headless

作者: 海国图智 USV 团队
版本: 0.1.0
"""

import argparse
import json
import os
import sys
import time
import signal
import subprocess
import threading
from pathlib import Path
from typing import Dict, List, Optional, Any

import yaml
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, Pose
from std_msgs.msg import Float64, Header

from usv_msgs.msg import (
    USVNavigationState,
    TrackedObjectArray,
    MissionStatus,
    SafetyEvent,
    ControlDiagnostics,
)


class ScenarioResult:
    """单个场景的运行结果"""

    def __init__(self, scenario_name: str):
        self.scenario_name = scenario_name
        self.passed: bool = False
        self.start_time: float = 0.0
        self.end_time: float = 0.0

        # 评估指标
        self.metrics: Dict[str, Any] = {}

        # 事件日志
        self.events: List[Dict] = []

        # 失败原因
        self.failure_reason: Optional[str] = None

    def to_dict(self) -> Dict:
        return {
            'scenario': self.scenario_name,
            'passed': self.passed,
            'duration_s': self.end_time - self.start_time,
            'metrics': self.metrics,
            'events': self.events,
            'failure_reason': self.failure_reason,
        }


class ScenarioMonitor(Node):
    """
    场景监控节点

    订阅 USV 的导航/感知/安全 topic，
    实时评估场景通过标准。
    """

    def __init__(self, scenario_config: Dict, result: ScenarioResult):
        super().__init__('usv_scenario_monitor')

        self._config = scenario_config
        self._result = result
        self._criteria = scenario_config['evaluation']['pass_criteria']

        # 实时状态
        self._usv_pose: Optional[Pose] = None
        self._target_pose: Optional[Point] = None  # 目标船位置
        self._min_distance: float = float('inf')
        self._heading_history: List[float] = []     # 航向历史（用于判断转向方向）
        self._colregs_compliant: Optional[bool] = None

        # 避让阶段检测
        self._evaluation_active = False
        self._maneuver_start_heading: Optional[float] = None

        # 订阅
        self._nav_sub = self.create_subscription(
            USVNavigationState,
            '/usv/navigation/state',
            self._nav_callback,
            10,
        )

        self._tracks_sub = self.create_subscription(
            TrackedObjectArray,
            '/usv/perception/tracks',
            self._tracks_callback,
            10,
        )

        self._safety_sub = self.create_subscription(
            SafetyEvent,
            '/usv/safety/events',
            self._safety_callback,
            10,
        )

        # 定时检查
        self._timeout = scenario_config['scenario']['run_time']
        self._start_time = time.time()
        self._check_timer = self.create_timer(1.0, self._periodic_check)

        self.get_logger().info(
            f'Scenario Monitor started: {scenario_config["scenario"]["name"]}'
        )

    def _nav_callback(self, msg: USVNavigationState) -> None:
        """记录 USV 导航状态"""
        self._usv_pose = msg.pose
        self._heading_history.append(msg.hdg)

        # 检测评价窗口
        if not self._evaluation_active and self._target_pose is not None:
            distance = self._compute_distance(msg.pose.position, self._target_pose)
            if distance < 500.0:
                self._evaluation_active = True
                self._maneuver_start_heading = msg.hdg
                self.get_logger().info(
                    f'Evaluation window started: distance={distance:.0f}m'
                )

    def _tracks_callback(self, msg: TrackedObjectArray) -> None:
        """从跟踪目标中提取目标船位置"""
        for obj in msg.objects:
            if obj.id == 0:  # 目标船 ID=0 (场景定义)
                self._target_pose = obj.position
                break

        # 更新最小距离
        if self._usv_pose is not None and self._target_pose is not None:
            distance = self._compute_distance(
                self._usv_pose.position, self._target_pose
            )
            if distance < self._min_distance:
                self._min_distance = distance

    def _safety_callback(self, msg: SafetyEvent) -> None:
        """记录安全事件"""
        self._result.events.append({
            'timestamp': time.time(),
            'level': msg.level,
            'code': msg.code,
            'description': msg.description,
        })

        # 紧急事件 → 立即失败
        if msg.level >= SafetyEvent.LEVEL_CRITICAL:
            self._result.failure_reason = (
                f'Safety critical: [{msg.code}] {msg.description}'
            )
            self._result.passed = False

    def _periodic_check(self) -> None:
        """定时检查: 超时、完成判定"""
        elapsed = time.time() - self._start_time

        # 超时检查
        if elapsed > self._timeout:
            self._finalize_evaluation()
            return

        # 避让完成检查 (目标已远离 >200m)
        if self._evaluation_active and self._target_pose is not None:
            distance = self._compute_distance(
                self._usv_pose.position, self._target_pose
            )
            if distance > 200.0 and self._min_distance < 200.0:
                # 已经经历了 CPA (最近点) 且目标已远离
                self._finalize_evaluation()
                return

    def _finalize_evaluation(self) -> None:
        """评估场景是否通过"""
        result = self._result
        result.end_time = time.time()

        # 1. 最小安全距离检查
        min_dist_ok = self._min_distance >= self._criteria['min_distance_to_target']
        result.metrics['min_distance'] = float(self._min_distance)
        result.metrics['min_distance_ok'] = min_dist_ok

        # 2. COLREGS Rule 14 合规: 必须右转
        if self._maneuver_start_heading is not None and len(self._heading_history) > 10:
            # 取避让开始后 2 秒内的航向变化
            eval_window = min(40, len(self._heading_history))  # ~2s @ 20Hz
            recent_headings = self._heading_history[-eval_window:]
            heading_change = self._normalize_angle(
                recent_headings[-1] - self._maneuver_start_heading
            )
            # 右转 = 航向角增大 (在 NED 坐标系中)
            rule14_ok = heading_change > 0.0  # 正变化 = 右转
        else:
            rule14_ok = False

        result.metrics['colregs_14_compliant'] = rule14_ok
        result.metrics['heading_change_rad'] = float(
            heading_change if self._maneuver_start_heading else 0.0
        )

        # 3. 综合判定
        all_checks = [
            min_dist_ok,
            rule14_ok,
            result.failure_reason is None,
        ]
        result.passed = all(all_checks)

        if not result.passed:
            failures = []
            if not min_dist_ok:
                failures.append(
                    f'Minimum distance {self._min_distance:.1f}m '
                    f'< {self._criteria["min_distance_to_target"]}m'
                )
            if not rule14_ok:
                failures.append('COLREGS Rule 14 violation (did not turn to starboard)')
            if result.failure_reason:
                failures.append(result.failure_reason)
            result.failure_reason = '; '.join(failures)

        self.get_logger().info(
            f'Scenario {"PASSED" if result.passed else "FAILED"}: '
            f'min_dist={self._min_distance:.1f}m, '
            f'colregs_14={"OK" if rule14_ok else "FAIL"}'
        )

        # 停止监控
        self._check_timer.cancel()

    @staticmethod
    def _compute_distance(p1: Point, p2: Point) -> float:
        """计算两点之间的水平距离"""
        dx = p1.x - p2.x
        dy = p1.y - p2.y
        return (dx**2 + dy**2)**0.5

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """标准化角度到 [-π, π]"""
        import math
        return math.atan2(math.sin(angle), math.cos(angle))


def load_scenario_config(scenario_name: str) -> Dict:
    """从 YAML 文件加载场景配置"""
    # 搜索路径
    search_paths = [
        Path(__file__).parent.parent / 'config',
        Path.cwd() / 'src' / 'usv_scenarios' / 'config',
        Path(os.environ.get('USV_SCENARIO_PATH', '')) / 'config',
    ]

    for search_path in search_paths:
        config_file = search_path / f'{scenario_name}.yaml'
        if config_file.exists():
            with open(config_file, 'r') as f:
                return yaml.safe_load(f)

    raise FileNotFoundError(
        f'Scenario config not found: {scenario_name}.yaml '
        f'(searched: {[str(p) for p in search_paths]})'
    )


def launch_gazebo_world(scenario_config: Dict, headless: bool = True) -> subprocess.Popen:
    """启动 Gazebo 世界"""
    world_file = scenario_config['scenario']['environment']['world_file']

    # 搜索 world 文件
    search_paths = [
        Path.cwd() / 'src' / 'usv_environment' / 'worlds',
        Path(os.environ.get('USV_WORLD_PATH', '')) / 'worlds',
    ]
    world_path = None
    for sp in search_paths:
        candidate = sp / world_file
        if candidate.exists():
            world_path = candidate
            break

    if world_path is None:
        raise FileNotFoundError(f'World file not found: {world_file}')

    cmd = ['gz', 'sim', '-r']
    if headless:
        cmd.append('-s')  # headless server
    cmd.append(str(world_path))

    self.get_logger().info(f'Launching Gazebo: {" ".join(cmd)}')
    return subprocess.Popen(cmd)


def run_scenario(
    scenario_name: str,
    headless: bool = True,
    timeout: Optional[int] = None,
) -> ScenarioResult:
    """
    运行单个场景并返回结果。

    Args:
        scenario_name: 场景名称 (不含 .yaml)
        headless: 是否 headless 运行
        timeout: 超时秒数 (覆盖配置)

    Returns:
        ScenarioResult
    """
    # 加载配置
    config = load_scenario_config(scenario_name)

    if timeout:
        config['scenario']['run_time'] = timeout

    result = ScenarioResult(scenario_name)
    result.start_time = time.time()

    # TODO: 启动 Gazebo + 生成 USV 和 目标船
    # 当前版本为骨架实现, 需要通过 launch 文件启动完整仿真环境
    #
    # 完整流程:
    #   1. gz sim -r <world_file> [-s]
    #   2. ros2 run ros_gz_sim create -name h7_usv -file h7_basic.urdf
    #   3. ros2 run ros_gz_sim create -name target_vessel -file container_ship.sdf
    #   4. ros2 launch usv_perception lidar_detector_launch.py
    #   5. ros2 launch usv_control mpc_heading_launch.py
    #   6. ros2 bag record <topics>
    #   7. 向 /usv/mission/set_mission 发送航点
    #   8. ScenarioMonitor 监控 → 评估

    rclpy.init(args=[])

    monitor = ScenarioMonitor(config, result)

    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        pass
    finally:
        monitor.destroy_node()
        rclpy.shutdown()

    return result


def run_batch(scenario_dir: str, headless: bool = True) -> List[ScenarioResult]:
    """批量运行场景目录中的所有场景"""
    results = []
    config_dir = Path(scenario_dir)

    for yaml_file in sorted(config_dir.glob('*.yaml')):
        scenario_name = yaml_file.stem
        self.get_logger().info(f'\n{"="*60}\n  Running: {scenario_name}\n{"="*60}')

        result = run_scenario(scenario_name, headless=headless)
        results.append(result)

    # 汇总报告
    passed = sum(1 for r in results if r.passed)
    self.get_logger().info(
        f'\n{"="*60}\n'
        f'  Results: {passed}/{len(results)} passed\n'
        f'{"="*60}'
    )

    for r in results:
        status = '✓' if r.passed else '✗'
        self.get_logger().info(f'  {status} {r.scenario_name}: {r.metrics}')

    return results


def main():
    parser = argparse.ArgumentParser(
        description='H-7 USV Scenario Runner'
    )
    parser.add_argument(
        '--scenario', '-s',
        type=str,
        help='Scenario name (without .yaml)',
    )
    parser.add_argument(
        '--scenario-dir', '-d',
        type=str,
        help='Directory containing scenario YAML files (batch mode)',
    )
    parser.add_argument(
        '--headless',
        action='store_true',
        default=True,
        help='Run Gazebo headless (no GUI)',
    )
    parser.add_argument(
        '--gui',
        action='store_true',
        help='Run Gazebo with GUI (overrides --headless)',
    )
    parser.add_argument(
        '--timeout',
        type=int,
        help='Override scenario timeout (seconds)',
    )
    parser.add_argument(
        '--output',
        type=str,
        default='scenario_results.json',
        help='Output JSON file for results',
    )

    args = parser.parse_args()
    headless = not args.gui

    if args.scenario_dir:
        results = run_batch(args.scenario_dir, headless=headless)
    elif args.scenario:
        result = run_scenario(
            args.scenario,
            headless=headless,
            timeout=args.timeout,
        )
        results = [result]

        # 单场景: 打印详细结果
        status = '✓ PASSED' if result.passed else '✗ FAILED'
        self.get_logger().info(
            f'\n  {status}\n'
            f'  Min distance: {result.metrics.get("min_distance", "N/A")}m\n'
            f'  COLREGS 14: {result.metrics.get("colregs_14_compliant", "N/A")}\n'
            f'  Duration: {result.end_time - result.start_time:.1f}s'
        )
        if result.failure_reason:
            self.get_logger().info(f'  Failure: {result.failure_reason}')
    else:
        parser.print_help()
        return

    # 保存结果
    output = {
        'timestamp': time.time(),
        'headless': headless,
        'results': [r.to_dict() for r in results],
        'summary': {
            'total': len(results),
            'passed': sum(1 for r in results if r.passed),
            'failed': sum(1 for r in results if not r.passed),
        },
    }

    with open(args.output, 'w') as f:
        json.dump(output, f, indent=2)

    self.get_logger().info(f'Results saved to {args.output}')


if __name__ == '__main__':
    main()
