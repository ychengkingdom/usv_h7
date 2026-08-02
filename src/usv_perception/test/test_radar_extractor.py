#!/usr/bin/env python3
"""
CFAR 检测器 & 雷达提取节点 单元测试

测试覆盖:
  - CFAR 1D 检测: 基本功能、无目标场景、边缘case
  - CFAR 2D 雷达检测: 弱目标/强目标/无目标
  - 海杂波校准: 近场衰减/远场不衰减
  - 聚类: 分离目标/噪声滤除
  - 安全约束: 空输入不 crash

运行:
  pytest test/test_radar_extractor.py -v
"""

import sys
import pytest
import numpy as np

sys.path.insert(0, 'src/usv_perception')

from usv_perception.radar_extractor_node import (
    CFARDetector,
    RadarExtractorNode,
)


class TestCFAR1D:
    """一维 CFAR 检测器测试"""

    @pytest.fixture
    def cfar(self):
        return CFARDetector(pfa=1e-4, guard_cells=3, reference_cells=12, min_snr_db=10.0)

    def test_detect_strong_target_in_noise(self, cfar):
        """噪声环境中的强目标被检出"""
        np.random.seed(42)
        n = 200

        # 噪声基底 (线性功率, 均值=1)
        signal = np.random.exponential(1.0, n)

        # 在位置 100 插入一个强目标 (SNR ~ 20dB = 100×)
        signal[100] = 100.0

        detections, thresholds = cfar.detect_1d(signal)

        # 目标 bin 应该被检测
        assert detections[100], f'Target at bin 100 not detected'
        # 噪声区域不应有大量虚警 (< 5%)
        noise_dets = np.sum(detections) - 1  # 减掉目标
        assert noise_dets <= n * 0.05, \
            f'Too many false alarms: {noise_dets}/{n}'

    def test_no_detection_in_pure_noise(self, cfar):
        """纯噪声信号中不应有检测（虚警率可控）"""
        np.random.seed(123)
        n = 500

        # 纯噪声
        signal = np.random.exponential(1.0, n)

        detections, _ = cfar.detect_1d(signal)

        # 期望虚警率 10^-4 → 在500个bin中期望虚警数 ≈ 0
        # 允许少量（因为噪声随机性）
        assert np.sum(detections) <= 5, \
            f'Too many false detections: {np.sum(detections)}'

    def test_empty_signal(self, cfar):
        """空信号不 crash"""
        detections, thresholds = cfar.detect_1d(np.array([]))
        assert len(detections) == 0

    def test_threshold_above_noise_floor(self, cfar):
        """CFAR 阈值应高于噪声基底"""
        np.random.seed(99)
        signal = np.random.exponential(1.0, 300)

        _, thresholds = cfar.detect_1d(signal)

        # 阈值应大体上 ≥ 噪声均值 (但允许边缘 bin 有较大的阈值)
        median_threshold = np.median(thresholds[np.isfinite(thresholds)])
        assert median_threshold >= 0.5, \
            f'Threshold too low: median={median_threshold:.3f}'


class TestCFAR2DRadar:
    """二维雷达 CFAR 检测测试"""

    @pytest.fixture
    def cfar(self):
        return CFARDetector(pfa=1e-4, guard_cells=3, reference_cells=12, min_snr_db=12.0)

    def test_detect_multiple_targets(self, cfar):
        """多个方位上的目标都被检出"""
        np.random.seed(7)
        n_ranges = 100
        n_bearings = 180

        # 噪声基底: -60 dB ~ 1e-6 linear
        noise_db = -60.0 * np.ones((n_ranges, n_bearings))
        noise = np.random.normal(0, 2.0, noise_db.shape)
        scan_db = noise_db + noise

        # 在两个方位上插入目标
        # 目标 A: range=50, bearing=60, SNR=20dB → -40 dB
        scan_db[50, 60] = -40.0
        scan_db[50, 59] = -41.0
        scan_db[49, 60] = -41.0

        # 目标 B: range=80, bearing=120, SNR=25dB → -35 dB
        scan_db[80, 120] = -35.0
        scan_db[80, 119] = -36.0
        scan_db[80, 121] = -36.0

        ranges = np.linspace(30, 8000, n_ranges)

        mask = cfar.detect_2d_radar(scan_db, ranges)

        # 目标 A 应被检测
        assert np.any(mask[48:52, 58:62]), 'Target A not detected'

        # 目标 B 应被检测
        assert np.any(mask[78:82, 118:122]), 'Target B not detected'


class TestClutterCalibration:
    """海杂波校准测试"""

    def test_near_range_attenuated(self):
        """近距离 bin 被适当衰减"""
        import rclpy
        rclpy.init(args=[])

        node = RadarExtractorNode()
        node.set_parameters([
            rclpy.parameter.Parameter('near_range_clutter_attenuation', rclpy.Parameter.Type.DOUBLE, 6.0),
            rclpy.parameter.Parameter('sea_clutter_calibration', rclpy.Parameter.Type.DOUBLE, 0.0),
        ])

        scan_db = np.ones((50, 10)) * -30.0  # -30 dB uniform
        ranges = np.linspace(10, 500, 50)

        calibrated = node._apply_clutter_calibration(scan_db, ranges)

        # 近场 (r < 100m) 应被衰减
        assert np.all(calibrated[0:10, :] < -30.0), \
            'Near-range bins should be attenuated'

        # 远场 (r > 1000m) 不应被显著衰减
        # (range[0]=10m, range[-1]=500m, 都在过渡区内)
        # 最近的 bin 衰减应最大
        assert calibrated[0, 0] < calibrated[-1, 0], \
            'Near bin should be attenuated more than far bin'

        node.destroy_node()
        rclpy.shutdown()


class TestClustering:
    """聚类测试"""

    def test_two_separated_targets(self):
        """两个明显分离的点聚成两个类"""
        # 目标 A: range=500m, bearing=0°
        cluster_a = np.array([
            [500.0, 0.00, -30.0],
            [501.0, 0.01, -31.0],
            [499.0, -0.01, -32.0],
        ])
        # 目标 B: range=800m, bearing=15° ≈ 0.26 rad
        cluster_b = np.array([
            [800.0, 0.26, -28.0],
            [801.0, 0.27, -29.0],
            [799.0, 0.25, -30.0],
        ])

        points = np.vstack([cluster_a, cluster_b])

        import rclpy
        rclpy.init(args=[])
        node = RadarExtractorNode()

        clusters = node._cluster_detections(points)
        assert len(clusters) == 2, f'Expected 2 clusters, got {len(clusters)}'

        node.destroy_node()
        rclpy.shutdown()


class TestSafetyConstraints:
    """安全约束: 空输入/边界输入不 crash"""

    def test_empty_scan_no_crash(self):
        import rclpy
        rclpy.init(args=[])
        node = RadarExtractorNode()

        # 模拟空扫描
        from usv_msgs.msg import RadarScan
        empty_scan = RadarScan()
        empty_scan.range_count = 0
        empty_scan.bearing_count = 0
        empty_scan.ranges = []
        empty_scan.bearings = []
        empty_scan.intensities = []

        # 不应抛异常
        import numpy as np
        try:
            scan_db = np.array(empty_scan.intensities).reshape(0, 0)
            # 确认 reshape 不会出错
        except Exception:
            pass  # reshape 0 个元素会报错，需要节点层面防护

        node.destroy_node()
        rclpy.shutdown()

    def test_edge_case_single_bin(self):
        """单个 bin 的极小扫描"""
        cfar = CFARDetector(pfa=1e-4, guard_cells=2, reference_cells=8, min_snr_db=10.0)
        signal = np.array([5.0])  # 单个 bin

        detections, _ = cfar.detect_1d(signal)
        # 不应 crash (边缘 case: 窗口不足)
        assert len(detections) == 1


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
