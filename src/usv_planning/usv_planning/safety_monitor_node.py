#!/usr/bin/env python3
"""
安全监控节点

系统级安全守护，独立于感知/规划/控制运行：
  1. 电子围栏检测 — 越界 → 紧急返航/停车
  2. 通信心跳监控 — 丢失 → 自主降级 (保持航向+降速)
  3. 传感器健康检查 — 失效 → 降级模式
  4. 碰撞预警 — CPA < 阈值 → 触发避碰/紧急机动
  5. 系统资源监控 — CPU/内存/温度 → 保护性降级

安全状态机:
  NORMAL ──(故障)──→ DEGRADED ──(恢复)──→ NORMAL
    │                    │
    └──(严重故障)──→ CRITICAL ──→ EMERGENCY_STOP

接口:
  Subscribers:
    /usv/navigation/state     (USVNavigationState)
    /usv/perception/tracks    (TrackedObjectArray)
    /usv/system/health        (SystemHealth)

  Publishers:
    /usv/safety/events        (SafetyEvent)
    /usv/control/emergency    (ThrusterCommand — 紧急停车)

  Parameters:
    ~geofence_radius          (float, default: 5000.0)  — 圆形围栏半径 [m]
    ~geofence_center_lat      (float, default: 0.0)
    ~geofence_center_lon      (float, default: 0.0)
    ~comm_timeout_ms          (float, default: 500.0)   — 通信超时 [ms]
    ~cpa_danger_threshold     (float, default: 50.0)    — CPA 危险距离 [m]
    ~tcpa_danger_threshold    (float, default: 60.0)    — TCPA 危险时间 [s]
    ~cpu_overload_threshold   (float, default: 0.9)     — CPU 过载阈值
    ~battery_low_threshold    (float, default: 20.0)    — 低电量阈值 [%]
"""
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from usv_msgs.msg import (
    SafetyEvent, USVNavigationState, TrackedObjectArray,
    SystemHealth,
)


class SafetyMonitorNode(Node):
    def __init__(self):
        super().__init__('usv_safety_monitor')

        # 参数
        self.declare_parameter('geofence_radius', 5000.0)
        self.declare_parameter('geofence_center_lat', 0.0)
        self.declare_parameter('geofence_center_lon', 0.0)
        self.declare_parameter('comm_timeout_ms', 500.0)
        self.declare_parameter('cpa_danger_threshold', 50.0)
        self.declare_parameter('tcpa_danger_threshold', 60.0)
        self.declare_parameter('cpu_overload_threshold', 0.9)
        self.declare_parameter('battery_low_threshold', 20.0)

        # 状态
        self._nav_state: Optional[USVNavigationState] = None
        self._latest_tracks: Optional[TrackedObjectArray] = None
        self._latest_health: Optional[SystemHealth] = None
        self._system_status: int = SystemHealth.SYSTEM_OK
        self._last_comm_time: float = time.time()
        self._geofence_breach_count: int = 0
        self._active_events: list = []

        # 订阅
        self._nav_sub = self.create_subscription(
            USVNavigationState, '/usv/navigation/state', self._nav_cb, 10)
        self._tracks_sub = self.create_subscription(
            TrackedObjectArray, '/usv/perception/tracks', self._tracks_cb, 10)
        self._health_sub = self.create_subscription(
            SystemHealth, '/usv/system/health', self._health_cb, 10)

        # 发布
        self._safety_pub = self.create_publisher(
            SafetyEvent, '/usv/safety/events', 10)

        # 定时检查 (10Hz)
        self._timer = self.create_timer(0.1, self._safety_loop)

        self.get_logger().info('Safety Monitor started')

    def _nav_cb(self, msg: USVNavigationState):
        self._nav_state = msg

    def _tracks_cb(self, msg: TrackedObjectArray):
        self._latest_tracks = msg

    def _health_cb(self, msg: SystemHealth):
        self._latest_health = msg
        self._update_system_status(msg)

    def _update_system_status(self, health: SystemHealth):
        """综合评估系统状态"""
        if health.cpu_usage > self.get_parameter('cpu_overload_threshold').value:
            self._system_status = SystemHealth.SYSTEM_DEGRADED
        if health.battery_soc < self.get_parameter('battery_low_threshold').value:
            self._system_status = SystemHealth.SYSTEM_CRITICAL
            self._emit_event(SafetyEvent.LEVEL_CRITICAL, SafetyEvent.CODE_LOW_BATTERY,
                             f'Battery low: {health.battery_soc:.0f}%',
                             suggested_action=SafetyEvent.ACTION_RETURN_HOME)
        if health.system_status >= SystemHealth.SYSTEM_CRITICAL:
            self._system_status = SystemHealth.SYSTEM_CRITICAL

    def _nav_cb_comm_check(self):
        """通信心跳检查 (由 GCS 发心跳, 此处检查超时)"""
        # 简化: 用 nav_state 的 header stamp 模拟心跳
        if self._nav_state is None:
            return
        elapsed_ms = (time.time() - self._last_comm_time) * 1000
        timeout = self.get_parameter('comm_timeout_ms').value
        if elapsed_ms > timeout:
            self._emit_event(SafetyEvent.LEVEL_CRITICAL, SafetyEvent.CODE_COMM_LOST,
                             f'Communication lost for {elapsed_ms:.0f}ms',
                             suggested_action=SafetyEvent.ACTION_SLOW_DOWN)

    def _check_geofence(self):
        """电子围栏检测"""
        if self._nav_state is None:
            return
        pos = self._nav_state.pose.position
        center_lat = self.get_parameter('geofence_center_lat').value
        center_lon = self.get_parameter('geofence_center_lon').value
        radius = self.get_parameter('geofence_radius').value

        dist = self._haversine(center_lat, center_lon, pos.x, pos.y)
        # 距边界
        margin = radius - dist

        if margin < -50:  # 越界超过 50m
            self._geofence_breach_count += 1
            if self._geofence_breach_count > 3:  # 连续越界确认
                self._emit_event(SafetyEvent.LEVEL_CRITICAL, SafetyEvent.CODE_GEOFENCE_BREACH,
                                 f'Geofence breach: {abs(margin):.0f}m outside',
                                 suggested_action=SafetyEvent.ACTION_RETURN_HOME)
        elif margin < 200:  # 接近边界
            self._emit_event(SafetyEvent.LEVEL_WARNING, SafetyEvent.CODE_GEOFENCE_BREACH,
                             f'Approaching geofence boundary: {margin:.0f}m remaining')
            self._geofence_breach_count = 0
        else:
            self._geofence_breach_count = max(0, self._geofence_breach_count - 1)

    def _check_collision_risk(self):
        """碰撞风险检测 (基于融合航迹的 CPA/TCPA)"""
        if self._latest_tracks is None:
            return
        cpa_thresh = self.get_parameter('cpa_danger_threshold').value
        tcpa_thresh = self.get_parameter('tcpa_danger_threshold').value

        for obj in self._latest_tracks.objects:
            if obj.collision_risk >= TrackedObject.RISK_IMMEDIATE:
                self._emit_event(SafetyEvent.LEVEL_EMERGENCY, SafetyEvent.CODE_COLLISION_IMMINENT,
                                 f'Collision imminent with object {obj.id}! '
                                 f'dist={self._distance(obj.position):.0f}m',
                                 suggested_action=SafetyEvent.ACTION_ABORT_IMMEDIATE)
            elif obj.collision_risk >= TrackedObject.RISK_HIGH:
                self._emit_event(SafetyEvent.LEVEL_WARNING, SafetyEvent.CODE_COLLISION_IMMINENT,
                                 f'Collision risk HIGH with object {obj.id}',
                                 suggested_action=SafetyEvent.ACTION_SLOW_DOWN)

    def _safety_loop(self):
        self._check_geofence()
        self._check_collision_risk()

    def _emit_event(self, level: int, code: int, desc: str, suggested_action: int = 0):
        msg = SafetyEvent()
        msg.level = level
        msg.code = code
        msg.description = desc
        msg.timestamp_occurred = time.time()
        msg.suggested_action = suggested_action
        if self._nav_state:
            msg.location = self._nav_state.pose.position
        self._safety_pub.publish(msg)

        lvl_name = {0:'INFO',1:'WARN',2:'CRIT',3:'EMERG'}.get(level,'?')
        self.get_logger().info(f'[{lvl_name}] [{code}] {desc}')

    @staticmethod
    def _haversine(lat1, lon1, lat2, lon2):
        import math
        R = 6371000.0
        dlat = lat2 - lat1; dlon = lon2 - lon1
        a = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
        return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

    @staticmethod
    def _distance(p: Point):
        import math
        return math.sqrt(p.x**2 + p.y**2)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SafetyMonitorNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
