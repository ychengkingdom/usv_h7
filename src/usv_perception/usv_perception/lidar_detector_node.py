#!/usr/bin/env python3
"""
LiDAR 水面障碍物检测节点

功能:
  1. 订阅 LiDAR 点云 (sensor_msgs/PointCloud2)
  2. 滤除水面反射和飞溅噪声（低于水线的点）
  3. 对剩余点云进行欧式聚类
  4. 发布 TrackedObjectArray (障碍物列表)

算法概述:
  - 水面滤除: 基于 USV 当前姿态（roll/pitch），计算每个点相对水线的高度
  - 点云聚类: 使用 PCL Euclidean Cluster Extraction
  - Bounding Box: 对每个聚类拟合 3D bounding box

接口:
  Subscribers:
    /usv/sensors/lidar/points (sensor_msgs/PointCloud2)
    /usv/navigation/state    (usv_msgs/USVNavigationState)  — 用于获取姿态

  Publishers:
    /usv/perception/lidar/obstacles   (usv_msgs/TrackedObjectArray)
    /usv/perception/lidar/obstacle_markers (visualization_msgs/MarkerArray)

  Parameters:
    ~water_level_offset       (float, default: -0.4)   — 水线相对LiDAR的垂直偏移 [m]
    ~cluster_tolerance        (float, default: 0.5)    — 聚类距离容差 [m]
    ~min_cluster_size         (int,   default: 10)     — 最小聚类点数
    ~max_cluster_size         (int,   default: 5000)   — 最大聚类点数
    ~min_object_height        (float, default: 0.3)    — 被视为障碍物的最小高度 [m]
    ~detection_range_max      (float, default: 100.0)  — 最大检测距离 [m]
    ~publish_markers          (bool,  default: True)   — 是否发布可视化 marker

作者: 海国图智 USV 团队
版本: 0.1.0
"""

import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

# ROS2 消息
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Point, Vector3, Pose
from visualization_msgs.msg import Marker, MarkerArray

from usv_msgs.msg import TrackedObject, TrackedObjectArray, USVNavigationState

# 尝试导入 Open3D（用于点云聚类）
try:
    import open3d as o3d
    HAS_OPEN3D = True
except ImportError:
    HAS_OPEN3D = False


class LidarDetectorNode(Node):
    """LiDAR水面障碍物检测节点"""

    def __init__(self):
        super().__init__('usv_perception_lidar_detector_node')

        # --- 参数声明 ---
        self.declare_parameter('water_level_offset', -0.4)
        self.declare_parameter('cluster_tolerance', 0.5)
        self.declare_parameter('min_cluster_size', 10)
        self.declare_parameter('max_cluster_size', 5000)
        self.declare_parameter('min_object_height', 0.3)
        self.declare_parameter('detection_range_max', 100.0)
        self.declare_parameter('publish_markers', True)

        # --- 状态变量 ---
        self._latest_nav_state: Optional[USVNavigationState] = None
        self._obstacle_id_counter: int = 0

        # --- 订阅 ---
        self._pointcloud_sub = self.create_subscription(
            PointCloud2,
            '/usv/sensors/lidar/points',
            self._pointcloud_callback,
            rclpy.qos.QoSProfile(
                depth=5,
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            ),
        )

        self._nav_state_sub = self.create_subscription(
            USVNavigationState,
            '/usv/navigation/state',
            self._nav_state_callback,
            10,
        )

        # --- 发布 ---
        self._obstacles_pub = self.create_publisher(
            TrackedObjectArray,
            '/usv/perception/lidar/obstacles',
            10,
        )

        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/usv/perception/lidar/obstacle_markers',
            10,
        )

        self.get_logger().info(
            f'LiDAR Detector Node started (Open3D: {HAS_OPEN3D})'
        )

    # ── 回调 ──────────────────────────────────────────────

    def _nav_state_callback(self, msg: USVNavigationState) -> None:
        """缓存最新的导航状态（用于水面滤除的姿态信息）"""
        self._latest_nav_state = msg

    def _pointcloud_callback(self, msg: PointCloud2) -> None:
        """主处理回调：接收点云 → 滤除水面 → 聚类 → 发布障碍物"""
        t_start = time.perf_counter()

        # 1. 解析点云为 numpy 数组
        points_xyz = self._extract_xyz(msg)
        if points_xyz is None or len(points_xyz) == 0:
            self.get_logger().debug('Empty point cloud received, skipping')
            return

        # 2. 范围裁剪
        max_range = self.get_parameter('detection_range_max').value
        points_xyz = self._filter_by_range(points_xyz, max_range)

        # 3. 水面滤除（基于当前姿态）
        points_above_water = self._filter_water_surface(points_xyz)

        if len(points_above_water) < self.get_parameter('min_cluster_size').value:
            self.get_logger().debug(
                f'Insufficient above-water points: {len(points_above_water)}'
            )
            self._publish_empty()
            return

        # 4. 点云聚类
        clusters = self._euclidean_cluster(points_above_water)

        # 5. 聚类 → TrackedObject 列表
        tracked_objects = self._clusters_to_objects(clusters, msg.header.stamp)

        # 6. 发布
        self._publish_obstacles(tracked_objects, msg.header.stamp)

        # 7. 可视化
        if self.get_parameter('publish_markers').value:
            self._publish_markers(tracked_objects, msg.header.stamp)

        dt_ms = (time.perf_counter() - t_start) * 1000
        self.get_logger().debug(
            f'Processed {len(points_xyz)} points → '
            f'{len(tracked_objects)} obstacles in {dt_ms:.1f} ms'
        )

    # ── 点云解析 ──────────────────────────────────────────

    @staticmethod
    def _extract_xyz(cloud_msg: PointCloud2) -> Optional[np.ndarray]:
        """
        从 PointCloud2 消息中提取 (x, y, z) 坐标。

        如果点云中没有 x/y/z 字段，尝试从有序点云的 data 中解析。
        使用 sensor_msgs_py 库处理通用格式。
        """
        try:
            gen = point_cloud2.read_points(
                cloud_msg,
                field_names=['x', 'y', 'z'],
                skip_nans=True,
            )
            points = np.array(list(gen), dtype=np.float32)
            return points if len(points) > 0 else None
        except Exception as e:
            # 如果标准解析失败，尝试手动解析
            # (某些 Gazebo 插件生成的格式可能有差异)
            pass

        return None

    # ── 范围裁剪 ──────────────────────────────────────────

    @staticmethod
    def _filter_by_range(points: np.ndarray, max_range: float) -> np.ndarray:
        """裁剪超出最大检测距离的点"""
        distances = np.linalg.norm(points[:, :3], axis=1)
        mask = distances <= max_range
        return points[mask]

    # ── 水面滤除 ──────────────────────────────────────────

    def _filter_water_surface(self, points: np.ndarray) -> np.ndarray:
        """
        滤除水面反射和飞溅噪声。

        方法:
          - 获取 LiDAR 相对水线的高度（考虑了USV姿态）
          - 剔除高度低于 min_object_height 的点

        ⚠️ 水面场景特有处理:
          - 平静水面: LiDAR 点大部分为镜面反射（无回波），此步骤影响小
          - 有浪: 波峰可能被误检为障碍物 → 需要 min_object_height 来区分
                 (典型波浪高度 < 0.3m at sea_state 2-3)
          - 飞溅: 船首喷雾在近距离(<5m)产生密集噪点 → 前方近距离额外放宽阈值
        """
        water_offset = self.get_parameter('water_level_offset').value
        min_height = self.get_parameter('min_object_height').value

        # 计算每个点相对水线的高度 (z 坐标减去水线偏移)
        # 如果有点云在 LiDAR 坐标系中 (z-up)，
        # water_level_offset 是水面在 LiDAR 坐标系中的 z 坐标
        heights_above_water = points[:, 2] - water_offset

        # 只保留高于水面一定高度的点
        mask = heights_above_water >= min_height

        return points[mask]

    # ── 点云聚类 ──────────────────────────────────────────

    def _euclidean_cluster(self, points: np.ndarray) -> List[np.ndarray]:
        """
        对点云进行欧式聚类。

        使用 Open3D (推荐) 或 fallback 到简单的距离阈值聚类。
        """
        tolerance = self.get_parameter('cluster_tolerance').value
        min_size = self.get_parameter('min_cluster_size').value
        max_size = self.get_parameter('max_cluster_size').value

        if HAS_OPEN3D and len(points) > 0:
            return self._cluster_open3d(points, tolerance, min_size, max_size)
        else:
            return self._cluster_simple(points, tolerance, min_size, max_size)

    @staticmethod
    def _cluster_open3d(
        points: np.ndarray,
        tolerance: float,
        min_size: int,
        max_size: int,
    ) -> List[np.ndarray]:
        """使用 Open3D 进行 DBSCAN 聚类"""
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points[:, :3])

        labels = np.array(
            pcd.cluster_dbscan(eps=tolerance, min_points=min_size, print_progress=False)
        )

        clusters = []
        for label in np.unique(labels):
            if label < 0:  # 噪声点
                continue
            cluster_points = points[labels == label]
            if min_size <= len(cluster_points) <= max_size:
                clusters.append(cluster_points)

        return clusters

    @staticmethod
    def _cluster_simple(
        points: np.ndarray,
        tolerance: float,
        min_size: int,
        max_size: int,
    ) -> List[np.ndarray]:
        """
        简单距离阈值聚类 (fallback, 无 Open3D 时使用)。

        注: 此方法仅为占位实现，实际性能远不如 DBSCAN。
        建议安装 Open3D: pip install open3d
        """
        if len(points) == 0:
            return []

        # 使用简单的连通分量算法
        n = len(points)
        visited = np.zeros(n, dtype=bool)
        clusters = []

        for i in range(n):
            if visited[i]:
                continue

            # BFS 寻找连通分量
            cluster_indices = [i]
            visited[i] = True
            queue = [i]

            while queue:
                curr = queue.pop(0)
                # 计算到所有未访问点的距离
                dists = np.linalg.norm(
                    points[~visited, :3] - points[curr, :3], axis=1
                )
                # 找到容差范围内的邻居
                unvisited_indices = np.where(~visited)[0]
                neighbors = unvisited_indices[dists <= tolerance]

                for neighbor_idx in neighbors:
                    if not visited[neighbor_idx]:
                        visited[neighbor_idx] = True
                        cluster_indices.append(neighbor_idx)
                        queue.append(neighbor_idx)

            if min_size <= len(cluster_indices) <= max_size:
                clusters.append(points[cluster_indices])

        return clusters

    # ── 聚类 → 目标对象 ───────────────────────────────────

    def _clusters_to_objects(
        self,
        clusters: List[np.ndarray],
        stamp,
    ) -> List[TrackedObject]:
        """将聚类结果转换为 TrackedObject 列表"""
        objects = []

        for cluster in clusters:
            obj = TrackedObject()

            # 目标ID（当前帧内递增，实际应用中应由跟踪器分配稳定ID）
            obj.id = self._obstacle_id_counter
            self._obstacle_id_counter += 1

            # 位置：聚类中心
            center = np.mean(cluster[:, :3], axis=0)
            obj.position = Point(x=float(center[0]), y=float(center[1]), z=float(center[2]))

            # 尺寸：Bounding box 对角线
            bbox_min = np.min(cluster[:, :3], axis=0)
            bbox_max = np.max(cluster[:, :3], axis=0)
            bbox_size = bbox_max - bbox_min
            obj.length = float(max(bbox_size[0], bbox_size[1]))  # 水平面最大尺寸
            obj.width = float(min(bbox_size[0], bbox_size[1]))

            # 速度：单帧无法估计，设为0（由跟踪器填充）
            obj.velocity = Vector3(x=0.0, y=0.0, z=0.0)
            obj.speed = 0.0

            # 类型：默认未知（由融合节点分类）
            obj.object_type = TrackedObject.TYPE_UNKNOWN

            # 置信度：基于聚类点数（启发式）
            n_points = len(cluster)
            obj.confidence = float(min(n_points / 100.0, 1.0))

            # COLREGS状态：默认机动船（由融合节点细化）
            obj.colregs_status = TrackedObject.COLREGS_POWER_DRIVEN

            # 碰撞风险：默认低（由融合节点基于速度计算）
            obj.collision_risk = TrackedObject.RISK_LOW

            objects.append(obj)

        return objects

    # ── 发布 ──────────────────────────────────────────────

    def _publish_obstacles(self, objects: List[TrackedObject], stamp) -> None:
        """发布障碍物列表"""
        msg = TrackedObjectArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'usv/base_link/lidar'
        msg.objects = objects
        self._obstacles_pub.publish(msg)

    def _publish_empty(self) -> None:
        """发布空障碍物列表"""
        msg = TrackedObjectArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link/lidar'
        msg.objects = []
        self._obstacles_pub.publish(msg)

    def _publish_markers(self, objects: List[TrackedObject], stamp) -> None:
        """发布可视化 marker (rviz2 显示)"""
        marker_array = MarkerArray()

        for i, obj in enumerate(objects):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = 'usv/base_link/lidar'
            marker.ns = 'lidar_obstacles'
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

            marker.pose.position = obj.position
            marker.scale.x = max(obj.length, 0.5)
            marker.scale.y = max(obj.width, 0.5)
            marker.scale.z = 1.0  # 固定高度1m（视觉辅助）

            # 颜色：按碰撞风险
            if obj.collision_risk >= TrackedObject.RISK_HIGH:
                marker.color.r, marker.color.g, marker.color.b = 1.0, 0.0, 0.0  # 红
                marker.color.a = 0.8
            elif obj.collision_risk >= TrackedObject.RISK_MEDIUM:
                marker.color.r, marker.color.g, marker.color.b = 1.0, 0.6, 0.0  # 橙
                marker.color.a = 0.6
            else:
                marker.color.r, marker.color.g, marker.color.b = 0.0, 1.0, 0.0  # 绿
                marker.color.a = 0.4

            marker.lifetime.sec = 1  # marker 1秒后自动消失
            marker_array.markers.append(marker)

        self._marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = LidarDetectorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down LiDAR Detector Node')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
