#!/usr/bin/env python3
"""
LiDAR 障碍物检测节点 单元测试

测试覆盖:
  - 点云解析: _extract_xyz
  - 范围裁剪: _filter_by_range
  - 水面滤除: _filter_water_surface
  - 点云聚类: _euclidean_cluster
  - 聚类→目标: _clusters_to_objects

运行:
  pytest test/test_lidar_detector.py -v
  或
  ros2 run usv_perception test_lidar_detector.py
"""

import sys
import pytest
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

# 将 usv_perception 加入 Python path
sys.path.insert(0, 'src/usv_perception')

from usv_perception.lidar_detector_node import LidarDetectorNode


class TestPointCloudParsing:
    """点云解析测试"""

    def test_extract_xyz_from_valid_cloud(self):
        """从有效点云消息中正确提取XYZ坐标"""
        # 构造测试点云
        points = np.array([
            [1.0, 2.0, 3.0],
            [4.0, 5.0, 6.0],
        ], dtype=np.float32)

        # 使用 sensor_msgs_py 创建 PointCloud2
        from sensor_msgs_py import point_cloud2
        header = {'frame_id': 'test'}
        cloud_msg = point_cloud2.create_cloud_xyz32(header, points)

        result = LidarDetectorNode._extract_xyz(cloud_msg)

        assert result is not None
        assert result.shape == (2, 3)
        np.testing.assert_array_almost_equal(result[0], [1.0, 2.0, 3.0])


class TestRangeFilter:
    """范围裁剪测试"""

    def test_points_within_range_preserved(self):
        """距离范围内的点被保留"""
        points = np.array([
            [10.0, 0.0, 1.0],
            [50.0, 0.0, 1.0],
            [120.0, 0.0, 1.0],  # 超出100m范围
        ])
        result = LidarDetectorNode._filter_by_range(points, max_range=100.0)
        assert len(result) == 2

    def test_boundary_point_preserved(self):
        """边界上的点被保留"""
        points = np.array([[100.0, 0.0, 0.0]])
        result = LidarDetectorNode._filter_by_range(points, max_range=100.0)
        assert len(result) == 1


class TestWaterSurfaceFilter:
    """水面滤除测试"""

    def test_above_water_points_preserved(self):
        """高于水面的点（真实障碍物）被保留"""
        # 构造一个模拟节点（只为了参数）
        import rclpy
        rclpy.init(args=[])
        node = LidarDetectorNode()

        # 水线在 z=-0.4，min_object_height=0.3
        # z=1.0 的点距水面 1.4m > 0.3m → 保留
        points = np.array([
            [5.0, 0.0, 1.0],   # 高于水面 → 保留
            [5.0, 0.0, 0.0],   # 在水面附近 → 剔除
            [5.0, 0.0, -0.3],  # 略高于水线 → 可能保留(看高度)
        ])
        result = node._filter_water_surface(points)
        # z=1.0 → height above water = 1.0 - (-0.4) = 1.4 > 0.3 ✓
        # z=0.0 → height above water = 0.0 - (-0.4) = 0.4 > 0.3 ✓
        # z=-0.3 → height above water = -0.3 - (-0.4) = 0.1 < 0.3 ✗
        assert len(result) == 2

        node.destroy_node()
        rclpy.shutdown()

    def test_empty_point_cloud(self):
        """空点云返回空数组"""
        import rclpy
        rclpy.init(args=[])
        node = LidarDetectorNode()
        points = np.empty((0, 3))
        result = node._filter_water_surface(points)
        assert len(result) == 0
        node.destroy_node()
        rclpy.shutdown()


class TestEuclideanClustering:
    """点云聚类测试"""

    def test_two_distinct_clusters(self):
        """两个明显分离的点簇 → 两个聚类"""
        # 簇A: (0,0) 附近
        cluster_a = np.random.normal(0, 0.1, (20, 3))
        # 簇B: (5,0) 附近
        cluster_b = np.random.normal(5, 0.1, (20, 3))
        cluster_b[:, 0] += 5.0

        points = np.vstack([cluster_a, cluster_b])

        clusters = LidarDetectorNode._cluster_simple(
            points, tolerance=0.5, min_size=5, max_size=100
        )

        assert len(clusters) == 2

    def test_noise_points_filtered(self):
        """孤立噪声点被滤除（不满足 min_cluster_size）"""
        # 一个密集簇 + 一些孤立点
        cluster = np.random.normal(0, 0.1, (20, 3))
        noise = np.random.uniform(-10, 10, (3, 3))  # 3个孤立噪声点

        points = np.vstack([cluster, noise])

        clusters = LidarDetectorNode._cluster_simple(
            points, tolerance=0.5, min_size=10, max_size=100
        )

        # 噪声点不够10个，被丢弃
        assert len(clusters) == 1
        assert len(clusters[0]) >= 10  # 主聚类


class TestClustersToObjects:
    """聚类→目标对象转换测试"""

    def test_single_cluster_produces_one_object(self):
        """单个聚类生成一个 TrackedObject"""
        import rclpy
        rclpy.init(args=[])
        node = LidarDetectorNode()

        cluster = np.array([
            [1.0, 0.0, 0.5],
            [1.1, 0.1, 0.6],
            [0.9, -0.1, 0.4],
        ])

        objects = node._clusters_to_objects([cluster], None)

        assert len(objects) == 1
        obj = objects[0]
        # 位置应为聚类中心
        assert pytest.approx(obj.position.x, abs=0.1) == 1.0
        assert pytest.approx(obj.position.y, abs=0.1) == 0.0
        # 置信度基于点数: 3/100 = 0.03
        assert obj.confidence == 0.03

        node.destroy_node()
        rclpy.shutdown()


class TestSafetyConstraints:
    """安全约束测试"""

    def test_empty_input_produces_empty_output(self):
        """空输入不导致crash，产生空输出"""
        import rclpy
        rclpy.init(args=[])
        node = LidarDetectorNode()

        # 模拟 _publish_empty 不抛出异常
        node._publish_empty()
        node._publish_obstacles([], None)

        node.destroy_node()
        rclpy.shutdown()

    def test_cluster_size_boundaries(self):
        """聚类尺寸边界测试"""
        # 点数恰好等于 min_cluster_size 的聚类应被保留
        min_size = 10
        cluster = np.random.normal(0, 0.1, (min_size, 3))

        clusters = LidarDetectorNode._cluster_simple(
            cluster, tolerance=0.5, min_size=min_size, max_size=1000
        )

        assert len(clusters) == 1


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
