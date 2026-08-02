#!/usr/bin/env python3
"""全局航线规划器 单元测试

测试: 航点插值、方位角计算、围栏判定、可行性检查
"""
import sys, pytest, math
sys.path.insert(0, 'src/usv_planning')
from usv_planning.global_planner_node import GlobalPlannerNode


class TestBearingAndDistance:
    def test_bearing_north(self):
        """正北方向 → 方位角 ≈ 0"""
        b = GlobalPlannerNode._bearing(0.0, 0.0, 1.0, 0.0)
        assert abs(b) < 0.01, f'Bearing to North should be ~0, got {b}'

    def test_bearing_east(self):
        """正东方向 → 方位角 ≈ π/2"""
        b = GlobalPlannerNode._bearing(0.0, 0.0, 0.0, 1.0)
        assert abs(b - math.pi/2) < 0.01

    def test_haversine_same_point(self):
        d = GlobalPlannerNode._haversine(0.0, 0.0, 0.0, 0.0)
        assert d < 0.01

    def test_haversine_one_degree(self):
        """1° 纬度差 ≈ 111km"""
        import math
        d = GlobalPlannerNode._haversine(0.0, 0.0, math.radians(1.0), 0.0)
        assert 110000 < d < 112000, f'1° lat should be ~111km, got {d/1000:.1f}km'


class TestGeofence:
    def test_point_inside_square(self):
        import rclpy; rclpy.init(args=[])
        node = GlobalPlannerNode()
        node._geofence_vertices = __import__('numpy').array([
            [0.0, 0.0], [0.0, 2.0], [2.0, 2.0], [2.0, 0.0]])
        assert node._point_in_geofence(1.0, 1.0)
        assert not node._point_in_geofence(3.0, 3.0)
        node.destroy_node(); rclpy.shutdown()

    def test_empty_geofence_always_ok(self):
        import rclpy; rclpy.init(args=[])
        node = GlobalPlannerNode()
        assert node._point_in_geofence(999.0, 999.0)
        node.destroy_node(); rclpy.shutdown()


class TestWaypointInterpolation:
    def test_no_interpolation_for_close_points(self):
        import rclpy; rclpy.init(args=[])
        node = GlobalPlannerNode()
        from usv_msgs.msg import MissionWaypoint
        wps = [
            MissionWaypoint(latitude=0.0, longitude=0.0, target_speed=20.0),
            MissionWaypoint(latitude=0.001, longitude=0.0, target_speed=20.0),
        ]
        result = node._interpolate_waypoints(wps, max_dist=5000.0)
        # 两点间距 ~111m < 5000m, 不应插值
        assert len(result) == 2
        node.destroy_node(); rclpy.shutdown()

    def test_interpolation_for_distant_points(self):
        import rclpy; rclpy.init(args=[])
        node = GlobalPlannerNode()
        from usv_msgs.msg import MissionWaypoint
        wps = [
            MissionWaypoint(latitude=0.0, longitude=0.0, target_speed=20.0),
            MissionWaypoint(latitude=0.1, longitude=0.0, target_speed=20.0),
        ]
        # 间距 ~11km > 5km → 需要插值
        result = node._interpolate_waypoints(wps, max_dist=5000.0)
        assert len(result) >= 3, f'Expected >=3 waypoints after interpolation, got {len(result)}'
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
