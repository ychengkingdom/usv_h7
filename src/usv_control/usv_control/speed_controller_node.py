#!/usr/bin/env python3
"""
航速控制器节点

基于推力-阻力模型的 PI + 前馈航速控制。
用于配合航向控制器实现完整的 USV 运动控制。

模型:  m·v̇ = T - D(v)  + τ_env
       其中 D(v) = D_lin·v + D_quad·v² (线性+二次阻力)
       T = K_T·throttle (推力指令)

控制律: throttle = feedforward(v_des) + Kp·(v_des - v) + Ki·∫(v_des - v)dt
         feedforward = D(v_des) / K_T  (稳态前馈)

接口:
  Subscribers:
    /usv/navigation/state          (USVNavigationState)
    /usv/control/desired_speed     (Float64)

  Publishers:
    /usv/control/thruster_cmd      (ThrusterCommand)
    /usv/control/speed_diagnostics (ControlDiagnostics)

  Parameters:
    ~K_T                        (float, default: 2500.0) — 推力常数 [N/unit]
    ~D_linear                   (float, default: 50.0)   — 线性阻尼 [N·s/m]
    ~D_quadratic                (float, default: 150.0)  — 二次阻尼 [N·s²/m²]
    ~mass                       (float, default: 2000.0) — 排水量 [kg]
    ~Kp                         (float, default: 500.0)  — 比例增益
    ~Ki                         (float, default: 80.0)   — 积分增益
    ~max_throttle               (float, default: 1.0)    — 最大油门
    ~max_reverse_throttle       (float, default: -0.3)   — 最大倒车油门
    ~control_frequency          (float, default: 20.0)   — 控制频率 [Hz]
    ~max_accel                  (float, default: 5.0)    — 最大加速度 [m/s²]
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Header
from usv_msgs.msg import ThrusterCommand, ControlDiagnostics, USVNavigationState


class SpeedControllerNode(Node):
    def __init__(self):
        super().__init__('usv_control_speed_node')

        # 模型参数
        self.declare_parameter('K_T', 2500.0)
        self.declare_parameter('D_linear', 50.0)
        self.declare_parameter('D_quadratic', 150.0)
        self.declare_parameter('mass', 2000.0)
        self.declare_parameter('Kp', 500.0)
        self.declare_parameter('Ki', 80.0)
        self.declare_parameter('max_throttle', 1.0)
        self.declare_parameter('max_reverse_throttle', -0.3)
        self.declare_parameter('control_frequency', 20.0)
        self.declare_parameter('max_accel', 5.0)

        self._desired_speed: float = 0.0         # m/s
        self._desired_speed_received = False
        self._latest_nav: USVNavigationState = None
        self._integral_error: float = 0.0
        self._prev_throttle: float = 0.0

        # 订阅
        self._nav_sub = self.create_subscription(
            USVNavigationState, '/usv/navigation/state', self._nav_cb,
            rclpy.qos.QoSProfile(depth=5, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT))
        self._speed_sub = self.create_subscription(
            Float64, '/usv/control/desired_speed', self._speed_cb, 10)

        # 发布
        self._thruster_pub = self.create_publisher(
            ThrusterCommand, '/usv/control/thruster_cmd', 10)
        self._diag_pub = self.create_publisher(
            ControlDiagnostics, '/usv/control/speed_diagnostics', 10)

        freq = self.get_parameter('control_frequency').value
        self._timer = self.create_timer(1.0 / freq, self._control_loop)

        self.get_logger().info(f'Speed Controller started @ {freq:.0f}Hz')

    def _nav_cb(self, msg: USVNavigationState):
        self._latest_nav = msg

    def _speed_cb(self, msg: Float64):
        self._desired_speed = msg.data
        self._desired_speed_received = True

    def _resistance(self, speed: float) -> float:
        """计算给定速度下的稳态阻力 [N]"""
        v = abs(speed)
        pl = self.get_parameter
        return pl('D_linear').value * v + pl('D_quadratic').value * v**2

    def _feedforward(self, v_des: float) -> float:
        """稳态前馈推力 → 油门映射"""
        K_T = self.get_parameter('K_T').value
        resistance = self._resistance(v_des)
        return np.sign(v_des) * resistance / K_T

    def _control_loop(self):
        if self._latest_nav is None:
            return

        t0 = time.perf_counter()
        pl = self.get_parameter
        Kp, Ki = pl('Kp').value, pl('Ki').value
        K_T = pl('K_T').value
        max_t = pl('max_throttle').value
        min_t = pl('max_reverse_throttle').value
        max_acc = pl('max_accel').value
        mass = pl('mass').value
        dt = 1.0 / pl('control_frequency').value

        v = self._latest_nav.sog
        v_des = self._desired_speed if self._desired_speed_received else 0.0

        # 加速度限制 (避免冲击)
        v_des_clamped = v + np.clip(v_des - v, -max_acc * dt, max_acc * dt)

        # PI 控制
        error = v_des_clamped - v
        self._integral_error += error * dt
        # 积分抗饱和
        max_integral = max_t / Ki * 0.8
        self._integral_error = np.clip(self._integral_error, -max_integral, max_integral)

        throttle_ff = self._feedforward(v_des_clamped)
        throttle_fb = (Kp * error + Ki * self._integral_error) / K_T
        throttle = np.clip(throttle_ff + throttle_fb, min_t, max_t)

        # 低速/零速: 如果期望速度为零且当前速度很低, 直接切空挡
        if abs(v_des) < 0.1 and abs(v) < 0.3:
            throttle = 0.0
            self._integral_error = 0.0

        self._prev_throttle = throttle

        # 发布推力指令
        cmd = ThrusterCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'usv/base_link'
        cmd.port_thrust = float(throttle)
        cmd.starboard_thrust = float(throttle)
        cmd.control_mode = ThrusterCommand.MODE_INDEPENDENT
        cmd.emergency_stop = False
        cmd.emergency_reverse = False
        self._thruster_pub.publish(cmd)

        # 诊断
        diag = ControlDiagnostics()
        diag.header = cmd.header
        diag.tracking_error_surge = float(error)
        diag.solver_time_ms = (time.perf_counter() - t0) * 1000
        diag.controller_active = True
        diag.in_safe_mode = False
        self._diag_pub.publish(diag)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(SpeedControllerNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
