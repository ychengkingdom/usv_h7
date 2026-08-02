#!/usr/bin/env python3
"""
航海雷达 CFAR 目标提取节点

功能:
  1. 订阅航海雷达扫描帧 (usv_msgs/RadarScan)
  2. CA-CFAR (Cell Averaging CFAR) 恒虚警检测 — 从海杂波中提取潜在目标
  3. DBSCAN 聚类 — 将邻近检测合并为独立目标
  4. 发布 RadarTarget 列表 — 距离/方位/强度/尺寸估计
  5. 发布 TrackedObjectArray — 供融合节点直接消费

CFAR 算法概述:
  - 检测单元 (CUT): 当前 bin
  - 保护单元 (Guard): CUT 两侧的 bin，防止目标能量泄漏影响阈值估计
  - 参考单元 (Reference): 保护单元外的 bin，用于估计局部噪声/杂波功率
  - 阈值: T = α × mean(reference_cells)
  - α (阈值因子): 由期望虚警率 P_fa 决定: α = N_ref × (P_fa^(-1/N_ref) - 1)

水面场景适配:
  - 海杂波在近距离 bin（<500m）显著增强 → 使用对数阈值校准
  - 雨杂波在大范围均匀分布 → 增加中值滤波去除
  - 近岸/港口: 大量固定回波（陆地/建筑物）→ 输出中包含强度信息供融合判断

接口:
  Subscribers:
    /usv/sensors/radar/scan  (usv_msgs/RadarScan)

  Publishers:
    /usv/perception/radar/targets    (usv_msgs/RadarTarget[])
    /usv/perception/radar/objects    (usv_msgs/TrackedObjectArray)
    /usv/perception/radar/markers    (visualization_msgs/MarkerArray)

  Parameters:
    ~pfa                        (float, default: 1e-4)  — 期望虚警率
    ~guard_cells                (int,   default: 3)     — 单侧保护单元数
    ~reference_cells            (int,   default: 12)    — 单侧参考单元数
    ~min_detection_snr          (float, default: 12.0)  — 最小检测SNR [dB]
    ~cluster_eps                (float, default: 2.5)   — DBSCAN距离容差 [bin单位]
    ~cluster_min_samples        (int,   default: 3)     — 最小聚类点数
    ~min_target_range           (float, default: 30.0)  — 最小检测距离 [m] (滤除近场飞溅)
    ~max_target_range           (float, default: 8000.0)— 最大检测距离 [m]
    ~sea_clutter_calibration    (float, default: 0.0)   — 海杂波校准偏移 [dB]

作者: 海国图智 USV 团队
版本: 0.1.0
"""

import time
from typing import List, Tuple, Optional

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point, Vector3, Pose
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header

from usv_msgs.msg import RadarScan, RadarTarget, TrackedObject, TrackedObjectArray

try:
    from sklearn.cluster import DBSCAN
    HAS_SKLEARN = True
except ImportError:
    HAS_SKLEARN = False


class CFARDetector:
    """
    CA-CFAR (Cell Averaging CFAR) 检测器

    在一维距离-方位扫描数据中，对每个距离 bin 沿方位维度执行 CFAR 检测。
    (对于航海雷达，目标在距离维度通常只占 1-2 个 bin,
     主要杂波变化在方位维度随海况变化)
    """

    def __init__(
        self,
        pfa: float = 1e-4,
        guard_cells: int = 3,
        reference_cells: int = 12,
        min_snr_db: float = 12.0,
    ):
        """
        Parameters:
            pfa: 期望虚警率 (Probability of False Alarm)
            guard_cells: 单侧保护单元数
            reference_cells: 单侧参考单元数
            min_snr_db: 最小检测信噪比阈值 [dB]
        """
        self.guard_cells = guard_cells
        self.reference_cells = reference_cells
        self.min_snr = 10 ** (min_snr_db / 10.0)  # dB → linear

        # 计算 CFAR 阈值因子 α
        # 双侧: N = 2 * reference_cells
        n_ref = 2 * reference_cells
        if pfa <= 0 or pfa >= 1:
            raise ValueError(f'P_fa must be in (0, 1), got {pfa}')
        self.alpha = n_ref * (pfa ** (-1.0 / n_ref) - 1.0)

        # 总窗宽
        self.window_size = 2 * (guard_cells + reference_cells) + 1

    def detect_1d(self, signal_linear: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        对一维信号执行 CFAR 检测。

        Parameters:
            signal_linear: 线性功率信号 (非 dB)

        Returns:
            detections: bool 数组, 每个 bin 是否检测到目标
            thresholds: float 数组, 每个 bin 的 CFAR 阈值
        """
        n = len(signal_linear)
        detections = np.zeros(n, dtype=bool)
        thresholds = np.zeros(n, dtype=float)

        half_win = self.window_size // 2

        for i in range(n):
            # 确定参考单元范围
            ref_start = max(0, i - half_win)
            ref_end = min(n, i + half_win + 1)

            # 保护单元范围
            guard_start = max(0, i - self.guard_cells)
            guard_end = min(n, i + self.guard_cells + 1)

            # 收集参考单元 (排除保护单元)
            ref_cells = []
            if ref_start < guard_start:
                ref_cells.extend(signal_linear[ref_start:guard_start])
            if guard_end < ref_end:
                ref_cells.extend(signal_linear[guard_end:ref_end])

            if len(ref_cells) == 0:
                # 边缘 case: 没有足够的参考单元
                thresholds[i] = np.inf
                continue

            # 噪声/杂波功率估计
            noise_estimate = np.mean(ref_cells)

            # CFAR 阈值
            threshold = self.alpha * noise_estimate
            thresholds[i] = threshold

            # 检测判定
            if signal_linear[i] > max(threshold, self.min_snr * noise_estimate):
                detections[i] = True

        return detections, thresholds

    def detect_2d_radar(
        self,
        scan_data_db: np.ndarray,
        ranges: np.ndarray,
    ) -> np.ndarray:
        """
        对雷达扫描数据 (range × bearing) 执行 CFAR 检测。

        策略: 沿方位维度 (axis=1) 对每个距离 bin 独立执行 CFAR。
        这是因为航海雷达的杂波特性随距离变化剧烈
        (近程海杂波强, 远程噪声主导)，
        但同一距离 bin 内方位维度统计特性相对稳定。

        Returns:
            detection_mask: (range_bins, bearing_bins) bool 数组
        """
        n_ranges, n_bearings = scan_data_db.shape
        detection_mask = np.zeros_like(scan_data_db, dtype=bool)

        for r in range(n_ranges):
            # dB → linear power
            signal_linear = 10 ** (scan_data_db[r, :] / 10.0)

            dets, _ = self.detect_1d(signal_linear)
            detection_mask[r, :] = dets

        return detection_mask


class RadarExtractorNode(Node):
    """航海雷达 CFAR 目标提取节点"""

    def __init__(self):
        super().__init__('usv_perception_radar_extractor_node')

        # --- 参数声明 ---
        self.declare_parameter('pfa', 1e-4)
        self.declare_parameter('guard_cells', 3)
        self.declare_parameter('reference_cells', 12)
        self.declare_parameter('min_detection_snr', 12.0)
        self.declare_parameter('cluster_eps', 2.5)
        self.declare_parameter('cluster_min_samples', 3)
        self.declare_parameter('min_target_range', 30.0)
        self.declare_parameter('max_target_range', 8000.0)
        self.declare_parameter('sea_clutter_calibration', 0.0)

        # 距离相关的海杂波衰减 (dB)，用于近程海杂波校准
        # 30m ~ 500m: 海杂波主导，需要更大的衰减
        # 500m ~ 2000m: 过渡区
        # >2000m: 噪声主导
        self.declare_parameter('near_range_clutter_attenuation', 6.0)

        # --- CFAR 检测器 ---
        self._reconfigure_cfar()

        # --- 状态变量 ---
        self._target_id_counter: int = 0
        self._last_scan_time = None

        # --- 订阅 ---
        self._radar_sub = self.create_subscription(
            RadarScan,
            '/usv/sensors/radar/scan',
            self._radar_callback,
            5,
        )

        # --- 发布 ---
        self._targets_pub = self.create_publisher(
            RadarTarget,
            '/usv/perception/radar/target',
            10,
        )

        self._objects_pub = self.create_publisher(
            TrackedObjectArray,
            '/usv/perception/radar/objects',
            10,
        )

        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/usv/perception/radar/markers',
            10,
        )

        # 参数动态更新回调
        self.add_on_set_parameters_callback(self._on_params_changed)

        self.get_logger().info(
            f'Radar Extractor Node started '
            f'(CFAR P_fa={self.get_parameter("pfa").value:.0e}, '
            f'Sklearn clustering: {HAS_SKLEARN})'
        )

    def _on_params_changed(self, params):
        """运行中参数动态更新"""
        for param in params:
            if param.name in ('pfa', 'guard_cells', 'reference_cells', 'min_detection_snr'):
                self._reconfigure_cfar()
                self.get_logger().info(f'CFAR reconfigured: {param.name}={param.value}')
        return rclpy.parameter.SetParametersResult(successful=True)

    def _reconfigure_cfar(self):
        """(重新)创建 CFAR 检测器"""
        self._cfar = CFARDetector(
            pfa=self.get_parameter('pfa').value,
            guard_cells=self.get_parameter('guard_cells').value,
            reference_cells=self.get_parameter('reference_cells').value,
            min_snr_db=self.get_parameter('min_detection_snr').value,
        )

    # ── 主回调 ────────────────────────────────────────────

    def _radar_callback(self, msg: RadarScan) -> None:
        """接收完整雷达扫描 → CFAR → 聚类 → 发布"""
        t_start = time.perf_counter()

        # 1. 解析扫描数据
        scan_data_db = np.array(msg.intensities, dtype=np.float64).reshape(
            msg.range_count, msg.bearing_count
        )
        ranges = np.array(msg.ranges, dtype=np.float64)
        bearings = np.array(msg.bearings, dtype=np.float64)

        # 2. 海杂波校准
        scan_data_db = self._apply_clutter_calibration(scan_data_db, ranges)

        # 3. CFAR 检测
        detection_mask = self._cfar.detect_2d_radar(scan_data_db, ranges)

        n_detections = np.sum(detection_mask)
        self.get_logger().debug(
            f'CFAR: {n_detections} detections from '
            f'{detection_mask.size} bins'
        )

        if n_detections == 0:
            self._publish_empty(msg.header)
            return

        # 4. 提取检测点坐标 (range, bearing, intensity)
        det_points = self._extract_detection_points(
            detection_mask, scan_data_db, ranges, bearings
        )

        # 5. DBSCAN 聚类
        clusters = self._cluster_detections(det_points)

        # 6. 聚类 → 目标列表
        radar_targets, tracked_objects = self._clusters_to_targets(
            clusters, msg.header, bearings
        )

        # 7. 发布
        self._publish_targets(radar_targets, msg.header)
        self._publish_objects(tracked_objects, msg.header)
        self._publish_markers(tracked_objects, msg.header)

        dt_ms = (time.perf_counter() - t_start) * 1000
        self._last_scan_time = msg.header.stamp

        self.get_logger().debug(
            f'Radar scan processed: {n_detections} detections → '
            f'{len(clusters)} clusters → {len(tracked_objects)} targets '
            f'({dt_ms:.1f} ms)'
        )

    # ── 海杂波校准 ────────────────────────────────────────

    def _apply_clutter_calibration(
        self,
        scan_data_db: np.ndarray,
        ranges: np.ndarray,
    ) -> np.ndarray:
        """
        海杂波距离相关校准。

        近距离海杂波强度显著高于远距离（Rayleigh 分布随距离衰减），
        但近距离的衰减不是完美的指数衰减，需要在 CFAR 前进行校准，
        使噪声基底在不同距离上趋于平坦。

        使用分段对数衰减模型:
          - < 100m: 减去固定衰减 (近场飞溅)
          - 100m ~ 1000m: 线性衰减
          - > 1000m: 不衰减
        """
        calibrated = scan_data_db.copy()
        calibration_offset = self.get_parameter('sea_clutter_calibration').value
        near_attenuation = self.get_parameter('near_range_clutter_attenuation').value

        for i, r in enumerate(ranges):
            if r < 100.0:
                # 近场强杂波
                calibrated[i, :] -= (near_attenuation + calibration_offset)
            elif r < 1000.0:
                # 过渡区: 线性减少衰减
                factor = 1.0 - (r - 100.0) / 900.0
                calibrated[i, :] -= (near_attenuation * factor + calibration_offset)
            else:
                calibrated[i, :] -= calibration_offset

        return calibrated

    # ── 检测点提取 ────────────────────────────────────────

    def _extract_detection_points(
        self,
        mask: np.ndarray,
        data_db: np.ndarray,
        ranges: np.ndarray,
        bearings: np.ndarray,
    ) -> np.ndarray:
        """
        从 CFAR 检测掩码中提取 (range, bearing, intensity_db) 点。

        额外检查:
          - 剔除小于 min_target_range 的点 (近场飞溅/船首波)
          - 剔除大于 max_target_range 的点
        """
        min_range = self.get_parameter('min_target_range').value
        max_range = self.get_parameter('max_target_range').value

        det_indices = np.argwhere(mask)
        points = []

        for ri, bi in det_indices:
            r = ranges[ri]
            if r < min_range or r > max_range:
                continue

            points.append([
                r,
                bearings[bi],
                data_db[ri, bi],
            ])

        return np.array(points) if points else np.empty((0, 3))

    # ── 聚类 ──────────────────────────────────────────────

    def _cluster_detections(self, points: np.ndarray) -> List[np.ndarray]:
        """
        对 CFAR 检测点进行空间聚类。

        使用 (range, bearing) 空间中的 DBSCAN。
        距离用 range (米), 方位用 cross-range (range × sin(Δbearing))。
        """
        if len(points) == 0:
            return []

        eps = self.get_parameter('cluster_eps').value
        min_samples = self.get_parameter('cluster_min_samples').value

        # 转换为伪笛卡尔坐标 (以船为原点的极坐标投影)
        # X = range × cos(bearing) — 但 bearing 是相对船艏
        # 更好的距离度量: 将 bearing 转为 cross-range distance
        ranges = points[:, 0]
        bearings = points[:, 1]

        # 在 (range, cross_range) 空间做聚类的特征向量
        # cross_range = range × bearing (小角度近似, bearing 已经是 rad)
        # 但为了使聚类 eps 的物理意义一致，使用:
        #   feature[0] = r (沿距离维度)
        #   feature[1] = r × b (沿方位维度的弧长)
        features = np.column_stack([
            ranges,
            ranges * bearings,
        ])

        if HAS_SKLEARN:
            # 使用 StandardScaler 使两个维度的 eps 可比
            from sklearn.preprocessing import StandardScaler
            scaler = StandardScaler()
            features_scaled = scaler.fit_transform(features)

            db = DBSCAN(eps=eps, min_samples=min_samples)
            labels = db.fit_predict(features_scaled)
        else:
            # Fallback: 简单连通分量聚类
            labels = self._simple_dbscan(features, eps, min_samples)

        # 按标签分组
        clusters = []
        for label in np.unique(labels):
            if label < 0:  # 噪声
                continue
            clusters.append(points[labels == label])

        return clusters

    @staticmethod
    def _simple_dbscan(
        features: np.ndarray,
        eps: float,
        min_samples: int,
    ) -> np.ndarray:
        """
        简单 DBSCAN fallback (无 sklearn 时使用)。

        近似算法: 对每个点找 eps-邻域内的邻居，
        若邻居数 ≥ min_samples，标记为核心点并扩展簇。
        """
        n = len(features)
        labels = -np.ones(n, dtype=int)
        current_label = 0

        # 预计算距离矩阵 (小数据集可接受)
        for i in range(n):
            if labels[i] >= 0:
                continue  # 已分配

            # 找邻居
            dists = np.linalg.norm(features - features[i], axis=1)
            neighbors = np.where(dists <= eps)[0]

            if len(neighbors) < min_samples:
                labels[i] = -1  # 噪声
                continue

            # 核心点: 创建新簇并扩展
            labels[i] = current_label
            seed_set = list(neighbors)
            seed_set.remove(i)

            while seed_set:
                q = seed_set.pop(0)
                if labels[q] == -1:
                    labels[q] = current_label  # 边界点
                elif labels[q] >= 0:
                    continue  # 已处理

                labels[q] = current_label
                q_dists = np.linalg.norm(features - features[q], axis=1)
                q_neighbors = np.where(q_dists <= eps)[0]

                if len(q_neighbors) >= min_samples:
                    seed_set.extend(
                        n for n in q_neighbors
                        if labels[n] < 0
                    )

            current_label += 1

        return labels

    # ── 聚类 → 目标 ───────────────────────────────────────

    def _clusters_to_targets(
        self,
        clusters: List[np.ndarray],
        header: Header,
        bearings: np.ndarray,
    ) -> Tuple[List[RadarTarget], List[TrackedObject]]:
        """将聚类转换为 RadarTarget 和 TrackedObject"""
        radar_targets = []
        tracked_objects = []

        for cluster in clusters:
            ranges_c = cluster[:, 0]
            bearings_c = cluster[:, 1]
            intensities_c = cluster[:, 2]

            # --- RadarTarget ---
            rt = RadarTarget()
            rt.id = self._target_id_counter

            # 加权平均位置 (按强度加权)
            if np.sum(intensities_c) > 1e-6:
                weights = intensities_c / np.sum(intensities_c)
            else:
                weights = np.ones_like(intensities_c) / len(intensities_c)

            rt.range = float(np.average(ranges_c, weights=weights))
            rt.bearing = float(np.average(bearings_c, weights=weights))
            rt.intensity = float(np.max(intensities_c))

            # 尺寸估计
            rt.range_spread = float(np.max(ranges_c) - np.min(ranges_c))
            bearing_spread_rad = float(np.max(bearings_c) - np.min(bearings_c))
            rt.bearing_spread = bearing_spread_rad

            # 运动判定: 交叉参考前帧 (TODO: 跟踪器负责)
            rt.is_moving = False

            radar_targets.append(rt)

            # --- TrackedObject ---
            obj = TrackedObject()
            obj.id = self._target_id_counter
            self._target_id_counter += 1

            # 极坐标 → 笛卡尔 (船体坐标系: x=船艏, y=右舷)
            r = rt.range
            b = rt.bearing
            obj.position = Point(
                x=r * np.cos(b),   # 船艏方向
                y=r * np.sin(b),   # 右舷方向
                z=0.0,
            )
            obj.velocity = Vector3(x=0.0, y=0.0, z=0.0)
            obj.speed = 0.0

            # 尺寸: 跨距近似 + cross-range 弧长近似
            c_range = r * abs(bearing_spread_rad)
            obj.length = max(rt.range_spread, c_range, 1.0)
            obj.width = min(rt.range_spread, c_range, 1.0)

            # 置信度: 基于检测点数和强度
            n_pts = len(cluster)
            snr_linear = 10 ** (rt.intensity / 10.0)
            obj.confidence = min(
                1.0,
                0.3 * min(n_pts / 10.0, 1.0) + 0.7 * min(snr_linear / 100.0, 1.0),
            )

            obj.object_type = TrackedObject.TYPE_UNKNOWN
            obj.colregs_status = TrackedObject.COLREGS_POWER_DRIVEN
            obj.collision_risk = TrackedObject.RISK_LOW

            tracked_objects.append(obj)

        return radar_targets, tracked_objects

    # ── 发布 ──────────────────────────────────────────────

    def _publish_targets(self, targets: List[RadarTarget], header: Header) -> None:
        """逐个发布 RadarTarget"""
        for rt in targets:
            # 每个 target 独立发布 (也可以后续封装 RadarTargetArray)
            self._targets_pub.publish(rt)

    def _publish_objects(self, objects: List[TrackedObject], header: Header) -> None:
        """发布 TrackedObjectArray"""
        msg = TrackedObjectArray()
        msg.header.stamp = header.stamp
        msg.header.frame_id = 'usv/base_link/radar'
        msg.objects = objects
        self._objects_pub.publish(msg)

    def _publish_empty(self, header: Header) -> None:
        """发布空列表 (本帧无检测)"""
        msg = TrackedObjectArray()
        msg.header.stamp = header.stamp if header else self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link/radar'
        msg.objects = []
        self._objects_pub.publish(msg)

    def _publish_markers(
        self,
        objects: List[TrackedObject],
        header: Header,
    ) -> None:
        """发布 rviz2 可视化 marker"""
        marker_array = MarkerArray()

        for i, obj in enumerate(objects):
            marker = Marker()
            marker.header.stamp = header.stamp
            marker.header.frame_id = 'usv/base_link/radar'
            marker.ns = 'radar_targets'
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD

            marker.pose.position = obj.position
            marker.pose.orientation.w = 1.0

            # 尺寸: 目标 estimated size
            marker.scale.x = max(obj.length, 2.0)
            marker.scale.y = max(obj.width, 2.0)
            marker.scale.z = 1.0

            # 颜色: 蓝色（雷达检测）
            marker.color.r = 0.0
            marker.color.g = 0.4
            marker.color.b = 1.0
            marker.color.a = min(0.3 + obj.confidence * 0.5, 0.9)

            marker.lifetime.sec = 3  # 雷达扫描 ~2.5s 一圈

            marker_array.markers.append(marker)

        self._marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = RadarExtractorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down Radar Extractor Node')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
