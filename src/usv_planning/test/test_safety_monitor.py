#!/usr/bin/env python3
"""安全监控节点 单元测试"""
import sys, pytest
sys.path.insert(0, 'src/usv_planning')
from usv_planning.safety_monitor_node import SafetyMonitorNode


class TestSafetyLogic:
    def test_geofence_distance(self):
        """Haversine 距离计算正确"""
        d = SafetyMonitorNode._haversine(0.0, 0.0, 1.0, 0.0)
        assert 110000 < d < 112000

    def test_no_crash_without_nav(self):
        """无导航数据时不 crash"""
        import rclpy; rclpy.init(args=[])
        node = SafetyMonitorNode()
        node._check_geofence()  # should not crash with None nav
        node._check_collision_risk()
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
