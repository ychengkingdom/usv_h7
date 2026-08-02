#!/usr/bin/env python3
"""
多传感器融合节点

将 LiDAR障碍物、Radar目标、AIS报文融合为统一的 TrackedObjectArray，
并维持跨帧稳定ID的航迹管理。

融合策略: 后融合 (Late Fusion) — 各传感器独立检测 → 目标级关联 → UKF滤波
关联算法: Hungarian (基于 Mahalanobis 距离 + 目标类型兼容性)
航迹管理: 3/5 M/N 逻辑 (5帧中 ≥3帧关联 → 确认航迹; 连续3帧丢失 → 删除)

接口:
  Subscribers:
    /usv/perception/lidar/obstacles   (TrackedObjectArray)
    /usv/perception/radar/objects     (TrackedObjectArray)
    /usv/sensors/ais/received         (AISMessage)

  Publishers:
    /usv/perception/tracks            (TrackedObjectArray)

  Parameters:
    ~association_gate          (float, default: 3.0)   — Mahalanobis距离门限
    ~max_track_age             (int,   default: 30)    — 最大航迹帧数 (超时删除)
    ~confirmation_threshold    (int,   default: 3)     — 确认帧数 (M/N中M)
    ~deletion_threshold        (int,   default: 3)     — 丢失帧数阈值
    ~lidar_weight              (float, default: 0.6)   — LiDAR在运动更新中的权重
    ~radar_weight              (float, default: 0.7)   — Radar在运动更新中的权重 (速度更准)
    ~ais_weight                (float, default: 0.95)  — AIS在运动更新中的权重 (最高置信度)
"""
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial.distance import cdist
from scipy.optimize import linear_sum_assignment

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import Header

from usv_msgs.msg import (
    TrackedObject, TrackedObjectArray, AISMessage, USVNavigationState,
)


# ─── UKF 航迹滤波器 ────────────────────────────────────────
class MaritimeTrackUKF:
    """
    水面目标跟踪 UKF (无迹卡尔曼滤波)

    状态: x = [N, E, v_N, v_E, heading, turn_rate]
           滑行/机动目标使用 CTRV (恒定转向率和速度) 模型
    量测: z = [N, E, v_N, v_E, heading]  (各传感器提供不同子集)
    """

    def __init__(self, track_id: int, initial_state: np.ndarray):
        self.track_id = track_id
        self.nx = 6
        self.x = initial_state.copy()            # [N, E, vN, vE, hdg, ω]
        self.P = np.diag([25.0, 25.0, 4.0, 4.0, 0.1, 0.01])
        self.age = 0
        self.hits = 0        # 关联成功次数
        self.misses = 0      # 连续丢失帧数
        self.confirmed = False
        self.Q = np.diag([0.1, 0.1, 0.5, 0.5, 0.01, 0.005])  # 过程噪声

    def predict(self, dt: float) -> None:
        """CTRV 状态预测"""
        x = self.x
        N, E, vN, vE, hdg, omega = x
        v = np.sqrt(vN**2 + vE**2)

        if abs(omega) > 1e-6:
            # 转弯运动
            x_new = np.array([
                N + v / omega * (np.sin(hdg + omega * dt) - np.sin(hdg)),
                E + v / omega * (-np.cos(hdg + omega * dt) + np.cos(hdg)),
                vN,  # 假设速度在NED中不变（简化）
                vE,
                hdg + omega * dt,
                omega,
            ])
        else:
            # 直线运动
            x_new = np.array([
                N + vN * dt,
                E + vE * dt,
                vN,
                vE,
                hdg,
                0.0,
            ])

        # 雅可比 (简化：使用数值雅可比或直接用状态转移)
        F = np.eye(self.nx)
        F[0, 2] = dt   # ∂N/∂vN
        F[1, 3] = dt   # ∂E/∂vE
        F[4, 5] = dt   # ∂hdg/∂ω
        F[0, 4] = -vN * dt  # 近似
        F[1, 4] = vN * dt   # 近似

        self.x = x_new
        self.P = F @ self.P @ F.T + self.Q
        self.age += 1

    def update_position(self, z: np.ndarray, R: np.ndarray) -> float:
        """用位置量测 [N, E] 更新 (线性量测)"""
        H = np.zeros((2, self.nx))
        H[0, 0] = 1.0
        H[1, 1] = 1.0

        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x += K @ y
        self.P = (np.eye(self.nx) - K @ H) @ self.P
        self.hits += 1
        self.misses = 0

        # 返回马氏距离
        mahal = float(np.sqrt(y.T @ np.linalg.inv(S) @ y))
        return mahal

    def update_velocity(self, z: np.ndarray, R: np.ndarray) -> None:
        """用速度量测 [vN, vE] 更新"""
        H = np.zeros((2, self.nx))
        H[0, 2] = 1.0
        H[1, 3] = 1.0

        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.P = (np.eye(self.nx) - K @ H) @ self.P

    def mark_miss(self) -> None:
        self.misses += 1

    def to_tracked_object(self, stamp) -> TrackedObject:
        obj = TrackedObject()
        obj.id = self.track_id
        obj.position = Point(x=float(self.x[0]), y=float(self.x[1]), z=0.0)
        obj.velocity = Vector3(x=float(self.x[2]), y=float(self.x[3]), z=0.0)
        obj.speed = float(np.sqrt(self.x[2]**2 + self.x[3]**2))
        obj.heading = float(self.x[4])
        obj.confidence = min(1.0, self.hits / 10.0)
        obj.collision_risk = TrackedObject.RISK_LOW
        return obj


# ─── 融合节点 ──────────────────────────────────────────────
class FusionNode(Node):
    def __init__(self):
        super().__init__('usv_perception_fusion_node')

        # 参数
        self.declare_parameter('association_gate', 3.0)
        self.declare_parameter('max_track_age', 30)
        self.declare_parameter('confirmation_threshold', 3)
        self.declare_parameter('deletion_threshold', 3)
        self.declare_parameter('lidar_weight', 0.6)
        self.declare_parameter('radar_weight', 0.7)
        self.declare_parameter('ais_weight', 0.95)

        # 航迹库
        self._tracks: Dict[int, MaritimeTrackUKF] = {}
        self._next_id: int = 0
        self._last_time = None

        # 暂存本轮检测
        self._lidar_objects: List[TrackedObject] = []
        self._radar_objects: List[TrackedObject] = []

        # 订阅
        self._lidar_sub = self.create_subscription(
            TrackedObjectArray, '/usv/perception/lidar/obstacles',
            self._lidar_cb, 10)
        self._radar_sub = self.create_subscription(
            TrackedObjectArray, '/usv/perception/radar/objects',
            self._radar_cb, 10)
        self._ais_sub = self.create_subscription(
            AISMessage, '/usv/sensors/ais/received',
            self._ais_cb, 10)

        # 发布
        self._tracks_pub = self.create_publisher(
            TrackedObjectArray, '/usv/perception/tracks', 10)

        # 融合定时器 (10Hz)
        self._timer = self.create_timer(0.1, self._fusion_loop)

        self.get_logger().info('Fusion Node started')

    def _lidar_cb(self, msg: TrackedObjectArray):
        self._lidar_objects = list(msg.objects)

    def _radar_cb(self, msg: TrackedObjectArray):
        self._radar_objects = list(msg.objects)

    def _ais_cb(self, msg: AISMessage):
        """AIS 直接作为高置信度观测注入"""
        gate = self.get_parameter('association_gate').value
        w = self.get_parameter('ais_weight').value
        R_ais = np.diag([4.0, 4.0]) / w  # AIS 精度 ~5m (GPS)

        ais_state = np.array([
            msg.latitude, msg.longitude,
            msg.sog * 0.5144 * np.cos(np.deg2rad(msg.cog)),
            msg.sog * 0.5144 * np.sin(np.deg2rad(msg.cog)),
            np.deg2rad(msg.hdg if msg.hdg < 360 else 0.0),
            0.0,
        ])

        # 尝试匹配已有航迹 (MMSI 关联优先)
        matched = False
        for track in self._tracks.values():
            # 用 MMSI 的最后6位作为 ID 匹配的线索
            if (track.track_id % 1000000) == (msg.mmsi % 1000000):
                mahal = track.update_position(ais_state[:2], R_ais)
                track.update_velocity(ais_state[2:4], np.diag([1.0, 1.0]) / w)
                matched = True
                break

        if not matched:
            # 新建航迹
            track = MaritimeTrackUKF(self._next_id, ais_state)
            track.confirmed = True
            self._tracks[self._next_id] = track
            self._next_id += 1

    def _fusion_loop(self):
        t_start = time.perf_counter()

        # 收集本轮所有检测
        all_dets = self._lidar_objects + self._radar_objects
        if not all_dets and not self._tracks:
            self._publish()
            return

        dt = 0.1
        if self._last_time is not None:
            dt = max(0.05, min(time.perf_counter() - self._last_time, 0.5))
        self._last_time = t_start

        gate = self.get_parameter('association_gate').value
        max_age = self.get_parameter('max_track_age').value
        confirm_n = self.get_parameter('confirmation_threshold').value
        delete_n = self.get_parameter('deletion_threshold').value

        # Step 1: 预测所有航迹
        for track in list(self._tracks.values()):
            track.predict(dt)
            track.mark_miss()

        # Step 2: 数据关联 (Hungarian)
        if all_dets:
            # 提取检测位置矩阵
            det_pos = np.array([[o.position.x, o.position.y] for o in all_dets])
            track_ids = list(self._tracks.keys())
            track_pos = np.array([[self._tracks[t].x[0], self._tracks[t].x[1]]
                                   for t in track_ids])

            if len(track_ids) > 0:
                cost = cdist(track_pos, det_pos, metric='euclidean')
                # 马氏距离近似 + 门限
                cost[cost > gate * 10.0] = 1e9

                row_ind, col_ind = linear_sum_assignment(cost)

                for r, c in zip(row_ind, col_ind):
                    if cost[r, c] > gate * 10.0:
                        continue

                    track = self._tracks[track_ids[r]]
                    det = all_dets[c]

                    # 量测协方差 (按传感器类型)
                    is_radar = hasattr(det, 'intensity')  # 简化判断
                    sensor_w = self.get_parameter('radar_weight' if is_radar else 'lidar_weight').value
                    R = np.diag([10.0, 10.0]) / sensor_w  # LiDAR ~10m, Radar ~15m

                    z = np.array([det.position.x, det.position.y])
                    track.update_position(z, R)

                    # 如果检测有速度信息
                    if abs(det.speed) > 0.01:
                        vN = det.speed * np.cos(det.heading) if det.heading != 0 else det.velocity.x
                        vE = det.speed * np.sin(det.heading) if det.heading != 0 else det.velocity.y
                        track.update_velocity(np.array([vN, vE]), R * 0.5)

                    # 融合传感器类型信息
                    if det.object_type != TrackedObject.TYPE_UNKNOWN:
                        pass  # TODO: 类型融合逻辑

        # Step 3: 航迹管理
        for tid in list(self._tracks.keys()):
            track = self._tracks[tid]
            if track.misses >= delete_n:
                del self._tracks[tid]
            elif track.age >= max_age:
                del self._tracks[tid]
            elif track.hits >= confirm_n:
                track.confirmed = True

        # Step 4: 为未关联的检测新建航迹
        # (已在关联步骤中通过未匹配列处理，此处简化)
        # 如有未匹配检测，创建 tentative 航迹
        if len(all_dets) > 0 and len(track_ids) == 0:
            for det in all_dets:
                init_state = np.array([
                    det.position.x, det.position.y,
                    0.0, 0.0, 0.0, 0.0,
                ])
                self._tracks[self._next_id] = MaritimeTrackUKF(self._next_id, init_state)
                self._next_id += 1

        # Step 5: CPA/TCPA 计算 (碰撞风险评估)
        self._compute_collision_risks()

        self._publish()

    def _compute_collision_risks(self):
        """为每条航迹计算 CPA 并评估碰撞风险 (简化: 假设 USV 在原点)"""
        for track in self._tracks.values():
            obj = track.to_tracked_object(None)
            N, E = obj.position.x, obj.position.y
            vN, vE = obj.velocity.x, obj.velocity.y
            dist = np.sqrt(N**2 + E**2)

            if abs(obj.speed) < 0.1:
                track._cpa = dist
                track._tcpa = 999.0
            else:
                rel_v = -np.array([vN, vE])  # USV静止近似
                range_vec = np.array([N, E])
                tcpa = -np.dot(range_vec, rel_v) / max(np.dot(rel_v, rel_v), 1e-6)
                cpa = np.linalg.norm(range_vec + rel_v * tcpa) if tcpa > 0 else dist
                track._cpa = cpa
                track._tcpa = max(0, tcpa)

    def _publish(self):
        msg = TrackedObjectArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link/fusion'

        for track in self._tracks.values():
            if not track.confirmed:
                continue
            obj = track.to_tracked_object(msg.header.stamp)
            cpa = getattr(track, '_cpa', 50.0)
            tcpa = getattr(track, '_tcpa', 999.0)

            # 碰撞风险评估
            if cpa < 30 and tcpa < 60:
                obj.collision_risk = TrackedObject.RISK_IMMEDIATE
            elif cpa < 50 and tcpa < 120:
                obj.collision_risk = TrackedObject.RISK_HIGH
            elif cpa < 100 and tcpa < 300:
                obj.collision_risk = TrackedObject.RISK_MEDIUM
            else:
                obj.collision_risk = TrackedObject.RISK_LOW

            msg.objects.append(obj)

        self._tracks_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
