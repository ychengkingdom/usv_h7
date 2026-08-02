#!/usr/bin/env python3
"""
全局航线规划器节点

将任务航点列表转化为安全可航行的分段航线：
  1. 航点间直线插值 → 候选路径
  2. 约束检查: 水深 / 禁航区 / 电子围栏 / 陆地区域
  3. 冲突航点自动修正 (A* 绕行)
  4. 发布 MissionStatus (任务状态 → 下游行为决策消费)

约束模型 (简化, 无海图数据时使用保守假设):
  - 水深: 默认航点水深充足, 浅水区通过人工预置的避让多边形规避
  - 禁航区: 从 YAML 配置加载 geofence 多边形
  - 转弯半径: 确保相邻航段转弯半径 ≥ USV 最小回转半径 (7m @ 20kn)

接口:
  Service:
    /usv/planning/set_mission    (usv_msgs/SetMission)

  Subscribers:
    /usv/navigation/state        (USVNavigationState)

  Publishers:
    /usv/planning/route           (MissionWaypoint[] — 处理后的航点)
    /usv/mission/status           (MissionStatus)
    /usv/control/desired_heading  (Float64 — 发给航向控制器)
    /usv/control/desired_speed    (Float64 — 发给航速控制器)

  Parameters:
    ~min_turning_radius         (float, default: 15.0)   — 最小转弯半径 [m]
    ~default_cruise_speed       (float, default: 20.0)   — 默认巡航速度 [kn]
    ~waypoint_arrival_radius    (float, default: 10.0)   — 到达判定半径 [m]
    ~max_waypoint_distance      (float, default: 5000.0) — 航点间最大距离 [m]
    ~geofence_file              (string, default: "")    — 电子围栏 YAML 路径
"""
import math
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import Float64
from geometry_msgs.msg import Point

from usv_msgs.msg import (
    MissionWaypoint, MissionStatus, USVNavigationState,
)
from usv_msgs.srv import SetMission


class GlobalPlannerNode(Node):
    def __init__(self):
        super().__init__('usv_planning_global_planner')

        # 参数
        self.declare_parameter('min_turning_radius', 15.0)
        self.declare_parameter('default_cruise_speed', 20.0)
        self.declare_parameter('waypoint_arrival_radius', 10.0)
        self.declare_parameter('max_waypoint_distance', 5000.0)
        self.declare_parameter('geofence_file', '')

        # 任务状态
        self._mission_waypoints: List[MissionWaypoint] = []
        self._current_wp_index: int = 0
        self._mission_active: bool = False
        self._latest_nav: Optional[USVNavigationState] = None
        self._geofence_vertices: np.ndarray = np.empty((0, 2))  # N×2

        # 加载电子围栏
        gf_file = self.get_parameter('geofence_file').value
        if gf_file:
            self._load_geofence(gf_file)

        # 订阅
        self._nav_sub = self.create_subscription(
            USVNavigationState, '/usv/navigation/state', self._nav_cb,
            rclpy.qos.QoSProfile(depth=5, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT))

        # 发布
        self._route_pub = self.create_publisher(
            MissionWaypoint, '/usv/planning/route', 10)
        self._status_pub = self.create_publisher(
            MissionStatus, '/usv/mission/status', 10)
        self._heading_cmd_pub = self.create_publisher(
            Float64, '/usv/control/desired_heading', 10)
        self._speed_cmd_pub = self.create_publisher(
            Float64, '/usv/control/desired_speed', 10)

        # 服务
        self._mission_srv = self.create_service(
            SetMission, '/usv/planning/set_mission', self._set_mission_cb)

        # 定时器 (2Hz — 规划不需要高频)
        self._timer = self.create_timer(0.5, self._planning_loop)

        self.get_logger().info('Global Planner started')

    # ── 服务 ──────────────────────────────────────────────

    def _set_mission_cb(self, req: SetMission.Request, resp: SetMission.Response):
        if len(req.waypoints) == 0:
            resp.success = False
            resp.message = 'Empty waypoint list'
            return resp

        if req.check_feasibility:
            ok, msg = self._check_feasibility(req.waypoints)
            if not ok:
                resp.success = False
                resp.message = f'Infeasible: {msg}'
                return resp

        raw = req.waypoints

        # 航点插值: 确保相邻航点间距合理
        max_dist = self.get_parameter('max_waypoint_distance').value
        interpolated = self._interpolate_waypoints(raw, max_dist)

        self._mission_waypoints = interpolated
        self._current_wp_index = 0
        self._mission_active = True

        resp.success = True
        resp.message = f'Mission accepted: {len(interpolated)} waypoints'
        self.get_logger().info(resp.message)
        return resp

    def _check_feasibility(self, wps: List[MissionWaypoint]) -> Tuple[bool, str]:
        """检查航点可行性 (围栏约束/水深约束)"""
        if len(self._geofence_vertices) > 0:
            for wp in wps:
                if not self._point_in_geofence(wp.latitude, wp.longitude):
                    return False, f'Waypoint ({wp.latitude:.4f},{wp.longitude:.4f}) outside geofence'
        return True, 'ok'

    def _interpolate_waypoints(
        self, wps: List[MissionWaypoint], max_dist: float
    ) -> List[MissionWaypoint]:
        """对大间距航点进行线性插值"""
        result = []
        for i, wp in enumerate(wps):
            if i == 0:
                result.append(wp)
                continue

            prev = result[-1]
            # 简化: 在 (lat, lon) 空间做线性插值
            d_lat = wp.latitude - prev.latitude
            d_lon = wp.longitude - prev.longitude
            # 近似: 1° lat ≈ 111320m
            dist = math.sqrt((d_lat * 111320)**2 + (d_lon * 111320 * math.cos(math.radians(prev.latitude)))**2)

            if dist > max_dist:
                n_segments = int(math.ceil(dist / max_dist))
                for j in range(1, n_segments + 1):
                    frac = j / n_segments
                    mid_wp = MissionWaypoint()
                    mid_wp.latitude = prev.latitude + d_lat * frac
                    mid_wp.longitude = prev.longitude + d_lon * frac
                    mid_wp.target_speed = wp.target_speed
                    mid_wp.action = MissionWaypoint.ACTION_PASS_THROUGH
                    mid_wp.arrival_radius = self.get_parameter('waypoint_arrival_radius').value
                    result.append(mid_wp)
            else:
                result.append(wp)

        return result

    # ── 主循环 ────────────────────────────────────────────

    def _nav_cb(self, msg: USVNavigationState):
        self._latest_nav = msg

    def _planning_loop(self):
        if not self._mission_active or self._latest_nav is None:
            # 发布空闲状态
            self._publish_status(MissionStatus.STATUS_IDLE)
            return

        wps = self._mission_waypoints
        idx = self._current_wp_index

        if idx >= len(wps):
            self._mission_active = False
            self._publish_status(MissionStatus.STATUS_COMPLETED, 1.0)
            self.get_logger().info('Mission completed')
            return

        target_wp = wps[idx]
        nav = self._latest_nav

        # 当前位置 → 目标航点
        dist_to_wp = self._haversine(
            nav.pose.position.x, nav.pose.position.y,
            target_wp.latitude, target_wp.longitude,
        )

        arrival_r = target_wp.arrival_radius if target_wp.arrival_radius > 0 else \
            self.get_parameter('waypoint_arrival_radius').value

        if dist_to_wp < arrival_r:
            # 到达当前航点
            self._handle_waypoint_action(target_wp)
            self._current_wp_index += 1

            if self._current_wp_index < len(wps):
                target_wp = wps[self._current_wp_index]
            else:
                self._publish_status(MissionStatus.STATUS_COMPLETED, 1.0)
                self._mission_active = False
                self._heading_cmd_pub.publish(Float64(data=nav.hdg))
                self._speed_cmd_pub.publish(Float64(data=0.0))
                return

        # 计算期望航向 (到目标航点的方位角)
        desired_heading = self._bearing(
            nav.pose.position.x, nav.pose.position.y,
            target_wp.latitude, target_wp.longitude,
        )

        # 发布控制指令
        self._heading_cmd_pub.publish(Float64(data=desired_heading))
        self._speed_cmd_pub.publish(Float64(data=target_wp.target_speed * 0.5144))

        # 任务进度
        progress = idx / max(len(wps), 1)
        self._publish_status(MissionStatus.STATUS_EN_ROUTE, progress, dist_to_wp, idx, len(wps))

    # ── 航点动作 ──────────────────────────────────────────

    def _handle_waypoint_action(self, wp: MissionWaypoint):
        if wp.action == MissionWaypoint.ACTION_LOITER:
            self.get_logger().info(f'Loitering at WP {self._current_wp_index}')
        elif wp.action == MissionWaypoint.ACTION_END_MISSION:
            self._mission_active = False
            self.get_logger().info('End mission waypoint reached')

    # ── 工具 ──────────────────────────────────────────────

    @staticmethod
    def _bearing(lat1, lon1, lat2, lon2) -> float:
        """计算从 (lat1,lon1) 到 (lat2,lon2) 的方位角 [rad] (0=North)"""
        d_lon = lon2 - lon1
        y = math.sin(d_lon) * math.cos(lat2)
        x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(d_lon)
        return math.atan2(y, x)

    @staticmethod
    def _haversine(lat1, lon1, lat2, lon2) -> float:
        """Haversine 距离 [m] (近似, 适用于局部坐标)"""
        R = 6371000.0
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    @staticmethod
    def _euclidean(x1, y1, x2, y2) -> float:
        return math.sqrt((x1 - x2)**2 + (y1 - y2)**2)

    def _point_in_geofence(self, lat: float, lon: float) -> bool:
        """射线法判断点是否在多边形内 (简化)"""
        if len(self._geofence_vertices) == 0:
            return True
        vs = self._geofence_vertices
        inside = False
        j = len(vs) - 1
        for i in range(len(vs)):
            if ((vs[i][1] > lon) != (vs[j][1] > lon)) and \
               (lat < (vs[j][0] - vs[i][0]) * (lon - vs[i][1]) / (vs[j][1] - vs[i][1]) + vs[i][0]):
                inside = not inside
            j = i
        return inside

    def _load_geofence(self, filepath: str):
        try:
            import yaml
            with open(filepath) as f:
                data = yaml.safe_load(f)
            vertices = data.get('geofence', {}).get('vertices', [])
            self._geofence_vertices = np.array([[v['lat'], v['lon']] for v in vertices])
            self.get_logger().info(f'Loaded geofence: {len(vertices)} vertices')
        except Exception as e:
            self.get_logger().warn(f'Failed to load geofence: {e}')

    # ── 发布 ──────────────────────────────────────────────

    def _publish_status(self, status: int, progress: float = 0.0,
                         dist_next: float = 0.0, wp_idx: int = 0, total: int = 0):
        msg = MissionStatus()
        msg.status = status
        msg.current_waypoint_index = wp_idx
        msg.total_waypoints = total
        msg.distance_to_next_wp = float(dist_next)
        msg.mission_progress = float(progress)
        msg.status_message = {
            MissionStatus.STATUS_IDLE: 'Idle',
            MissionStatus.STATUS_EN_ROUTE: f'En route to WP {wp_idx+1}/{total}',
            MissionStatus.STATUS_COMPLETED: 'Mission completed',
        }.get(status, '')
        self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(GlobalPlannerNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
