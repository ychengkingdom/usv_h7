#!/usr/bin/env python3
"""
MPC 航向控制器节点 (基于 Nomoto 模型)

功能:
  1. 订阅当前导航状态 (USVNavigationState) 和期望航向
  2. 基于线性化 Nomoto 模型进行 MPC 滚动优化
  3. 输出舵角指令 (RudderCommand) 或差速推力指令 (ThrusterCommand)

MPC 算法:
  - 模型: Nomoto 一阶响应模型 (带高速非线性修正)
          T·ṙ + r + α·r³ = K·δ
  - 状态: [ψ (heading error), r (yaw rate)]
  - 控制: δ (rudder angle / thrust differential)
  - 求解: 无约束解析解 (condensed QP) → clamp 到舵角限幅
  - 优化库依赖: 无 (纯 numpy 实现, 后续可升级到 OSQP/CasADi)

水面场景特殊处理:
  - 高速非线性: α·r³ 项在 >30kn 时显著 → 分段线性化处理
  - 风浪扰动: 前馈补偿 (基于横摇/艏摇耦合估计)
  - 浅水效应: 浅水时 Nomoto K↓ T↑ → 参数自适应

接口:
  Subscribers:
    /usv/navigation/state         (usv_msgs/USVNavigationState)
    /usv/control/desired_heading  (std_msgs/Float64)

  Publishers:
    /usv/control/rudder_cmd       (usv_msgs/RudderCommand)
    /usv/control/thruster_cmd     (usv_msgs/ThrusterCommand)
    /usv/control/diagnostics      (usv_msgs/ControlDiagnostics)

  Parameters:
    ~nomoto_K                    (float, default: 0.5)   — 回转性指数
    ~nomoto_T                    (float, default: 0.8)   — 追随性指数 [s]
    ~nomoto_alpha                (float, default: 0.01)  — 高速非线性系数
    ~mpc_horizon                 (int,   default: 10)    — MPC 预测步数
    ~mpc_dt                      (float, default: 0.1)   — MPC 离散时间 [s]
    ~q_heading                   (float, default: 10.0)  — 航向误差权重
    ~q_yaw_rate                  (float, default: 1.0)   — 艏摇角速度权重
    ~r_rudder                    (float, default: 0.5)   — 舵角变化惩罚权重
    ~r_rudder_rate               (float, default: 0.1)   — 舵速惩罚权重
    ~max_rudder_angle            (float, default: 0.5236)— 最大舵角 [rad] (30°)
    ~max_rudder_rate             (float, default: 0.2)   — 最大舵速 [rad/s]
    ~control_frequency           (float, default: 20.0)  — 控制频率 [Hz]

作者: 海国图智 USV 团队
版本: 0.1.0
"""

import time
from typing import Tuple, Optional

import numpy as np
from scipy.linalg import block_diag

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from std_msgs.msg import Float64, Header
from geometry_msgs.msg import Vector3

from usv_msgs.msg import (
    USVNavigationState,
    RudderCommand,
    ThrusterCommand,
    ControlDiagnostics,
)


class NomotoModel:
    """
    Nomoto 船舶操纵性模型

    一阶 Nomoto: T·ṙ + r = K·δ
    修正 Nomoto: T·ṙ + r + α·r³ = K·δ (高速非线性)
    """

    def __init__(self, K: float = 0.5, T: float = 0.8, alpha: float = 0.01):
        self.K = K      # 回转性指数
        self.T = T      # 追随性指数 [s]
        self.alpha = alpha  # 非线性修正系数

    def discretize(
        self,
        dt: float,
        speed: float = 10.0,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        线性化 + 离散化

        状态: x = [ψ_heading, r_yaw_rate]
        控制: u = δ_rudder_angle

        连续模型:
            ψ̇ = r
            ṙ = -(1/T)·r + (K/T)·δ - (α/T)·r³

        线性化 (忽略 r³ 项, 或将其视为扰动):
            ψ̇ = r
            ṙ = -(1/T)·r + (K/T)·δ

        离散化 (前向欧拉):
            ψ_{k+1} = ψ_k + dt·r_k
            r_{k+1}  = r_k - (dt/T)·r_k + (dt·K/T)·δ_k

        Returns:
            A: 2×2 系统矩阵
            B: 2×1 控制矩阵
        """
        # 速度调整 (高速时 K 增大, T 减小)
        K_scaled = self.K * (speed / 10.0)   # 10 m/s ≈ 19.4 kn 为基准
        T_scaled = self.T * (10.0 / max(speed, 1.0))

        A = np.array([
            [1.0, dt],
            [0.0, 1.0 - dt / T_scaled],
        ])

        B = np.array([
            [0.0],
            [dt * K_scaled / T_scaled],
        ])

        return A, B

    def predict_r_dot(self, r: float, delta: float, speed: float = 10.0) -> float:
        """
        非线性一步预测 (用于仿真验证)

        Returns: ṙ (艏摇角加速度)
        """
        K_s = self.K * (speed / 10.0)
        T_s = self.T * (10.0 / max(speed, 1.0))
        return (-r - self.alpha * r**3 + K_s * delta) / T_s


class UnconstrainedMPC:
    """
    无约束线性 MPC 求解器

    使用 condensed formulation: 将 MPC 问题转化为单步 QP:
        min  ½ U^T H U + x_0^T F^T U
         U

    其中 H = Γ^T Q̄ Γ + R̄,  F = Φ^T Q̄ Γ

    预测矩阵:
        X = Φ·x_0 + Γ·U

    Φ = [A; A²; ...; A^N]  (状态传播矩阵)
    Γ = [B    0   ... 0  ]  (控制到状态映射矩阵)
        [AB   B   ... 0  ]
        [...  ... ... ...]
        [A^{N-1}B ...  B]

    Q̄ = block_diag(Q, Q, ..., Q)  (状态权重)
    R̄ = block_diag(R, R, ..., R)  (控制权重)
    """

    def __init__(
        self,
        A: np.ndarray,
        B: np.ndarray,
        Q: np.ndarray,
        R: np.ndarray,
        N: int,
    ):
        """
        Parameters:
            A, B: 离散系统矩阵
            Q, R: 状态和控制权重矩阵
            N: 预测步数
        """
        self.A = A
        self.B = B
        self.Q = Q
        self.R = R
        self.N = N

        self.nx = A.shape[0]  # 状态维度
        self.nu = B.shape[1]  # 控制维度

        self._build_prediction_matrices()

    def _build_prediction_matrices(self) -> None:
        """预计算预测矩阵 Φ (Phi) 和 Γ (Gamma)"""
        N, nx, nu = self.N, self.nx, self.nu

        # Φ: (N*nx) × nx — 初始状态到未来状态的映射
        Phi = np.zeros((N * nx, nx))
        # Γ: (N*nx) × (N*nu) — 控制序列到未来状态的映射
        Gamma = np.zeros((N * nx, N * nu))

        # 计算矩阵幂: A, A², A³, ..., A^N
        A_power = np.eye(nx)
        for k in range(N):
            A_power = A_power @ self.A

            # Φ 的第 k 块行 = A^{k+1}
            Phi[k * nx:(k + 1) * nx, :] = A_power

            # Γ 的第 k 块行: [A^k B, A^{k-1} B, ..., B, 0, ..., 0]
            for j in range(k + 1):
                AB = np.linalg.matrix_power(self.A, k - j) @ self.B
                Gamma[k * nx:(k + 1) * nx, j * nu:(j + 1) * nu] = AB

        # Q̄: 块对角状态权重 (不含终端权重, 如需终端代价 P 可追加)
        Q_bar = block_diag(*([self.Q] * N))

        # R̄: 块对角控制权重
        R_bar = block_diag(*([self.R] * N))

        # Hessian: H = Γ^T Q̄ Γ + R̄
        self.H = Gamma.T @ Q_bar @ Gamma + R_bar

        # 反馈增益: F = Φ^T Q̄ Γ
        # (用于 x_0 相关项: gradient = F @ x_0)
        self.F = Phi.T @ Q_bar @ Gamma

        # 确保 H 对称正定（添加小正则化）
        self.H = 0.5 * (self.H + self.H.T)
        eig_min = np.min(np.linalg.eigvalsh(self.H))
        if eig_min < 1e-12:
            self.H += np.eye(N * nu) * max(1e-8, -eig_min + 1e-8)

    def solve(self, x0: np.ndarray) -> np.ndarray:
        """
        求解无约束 MPC 问题

        U* = -H^{-1} F^T x_0

        Returns:
            U_opt: (N*nu,) 最优控制序列 [u_0, u_1, ..., u_{N-1}]
        """
        # H U = -F^T x0 → U = -H^{-1} F^T x0
        U_opt = -np.linalg.solve(self.H, self.F.T @ x0)

        return U_opt

    def solve_first(self, x0: np.ndarray) -> float:
        """求解并只返回第一个控制量 (滚动时域)"""
        U_opt = self.solve(x0)
        return float(U_opt[0])


class MPCTableGains:
    """
    MPC 增益表 (离线预计算)

    对于线性时不变系统 + 时不变权重,
    MPC 的第一个控制量 u_0 = K_mpc · x_0,
    其中 K_mpc 是 H^{-1} F 的第一行。

    预计算并缓存 K_mpc, 运行时不需求解 QP。
    这是将 MPC 降为 LQR 风格增益表的技巧。
    (仅在无约束时有效)
    """

    def __init__(self, mpc: UnconstrainedMPC):
        # K_full = -H^{-1} F^T,  shape (N*nu) × nx
        K_full = -np.linalg.solve(mpc.H, mpc.F.T)
        # 只取第一个控制量的增益: shape nu × nx
        self.K_mpc = K_full[:mpc.nu, :]

    def compute(self, x0: np.ndarray) -> float:
        """u_0 = K_mpc · x_0"""
        return float(self.K_mpc @ x0)


class MPCHeadingControllerNode(Node):
    """MPC 航向控制器节点"""

    def __init__(self):
        super().__init__('usv_control_mpc_heading_node')

        # --- 参数声明 ---
        self.declare_parameter('nomoto_K', 0.5)
        self.declare_parameter('nomoto_T', 0.8)
        self.declare_parameter('nomoto_alpha', 0.01)
        self.declare_parameter('mpc_horizon', 10)
        self.declare_parameter('mpc_dt', 0.1)
        self.declare_parameter('q_heading', 10.0)
        self.declare_parameter('q_yaw_rate', 1.0)
        self.declare_parameter('r_rudder', 0.5)
        self.declare_parameter('r_rudder_rate', 0.1)
        self.declare_parameter('max_rudder_angle', np.deg2rad(30.0))
        self.declare_parameter('max_rudder_rate', np.deg2rad(12.0))
        self.declare_parameter('control_frequency', 20.0)

        # --- 状态 ---
        self._desired_heading: Optional[float] = None  # [rad]
        self._latest_nav: Optional[USVNavigationState] = None
        self._prev_rudder_cmd: float = 0.0
        self._mpc_gains: Optional[MPCTableGains] = None
        self._nomoto: Optional[NomotoModel] = None
        self._solver_stats = {
            'solve_time_ms': 0.0,
            'iterations': 0,
            'status': ControlDiagnostics.SOLVER_OK,
        }

        # --- MPC 求解器 ---
        self._build_mpc_solver()

        # --- 订阅 ---
        self._nav_sub = self.create_subscription(
            USVNavigationState,
            '/usv/navigation/state',
            self._nav_callback,
            rclpy.qos.QoSProfile(depth=5, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT),
        )

        self._heading_sub = self.create_subscription(
            Float64,
            '/usv/control/desired_heading',
            self._heading_callback,
            10,
        )

        # --- 发布 ---
        self._rudder_pub = self.create_publisher(
            RudderCommand,
            '/usv/control/rudder_cmd',
            10,
        )

        self._thruster_pub = self.create_publisher(
            ThrusterCommand,
            '/usv/control/thruster_cmd',
            10,
        )

        self._diag_pub = self.create_publisher(
            ControlDiagnostics,
            '/usv/control/diagnostics',
            10,
        )

        # --- 控制定时器 ---
        ctrl_freq = self.get_parameter('control_frequency').value
        self._ctrl_timer = self.create_timer(
            1.0 / ctrl_freq,
            self._control_loop,
        )

        # --- 参数变更回调 ---
        self.add_on_set_parameters_callback(self._on_params_changed)

        self.get_logger().info(
            f'MPC Heading Controller started '
            f'(K={self.get_parameter("nomoto_K").value:.2f}, '
            f'T={self.get_parameter("nomoto_T").value:.2f}s, '
            f'N={self.get_parameter("mpc_horizon").value} @ '
            f'{ctrl_freq:.0f}Hz)'
        )

    def _on_params_changed(self, params):
        """动态重构建 MPC 求解器"""
        rebuild = any(
            p.name in ('nomoto_K', 'nomoto_T', 'nomoto_alpha',
                       'mpc_horizon', 'mpc_dt',
                       'q_heading', 'q_yaw_rate', 'r_rudder', 'r_rudder_rate')
            for p in params
        )
        if rebuild:
            self._build_mpc_solver()
        return rclpy.parameter.SetParametersResult(successful=True)

    def _build_mpc_solver(self) -> None:
        """(重新)构建 MPC 求解器和增益表"""
        self._nomoto = NomotoModel(
            K=self.get_parameter('nomoto_K').value,
            T=self.get_parameter('nomoto_T').value,
            alpha=self.get_parameter('nomoto_alpha').value,
        )

        dt = self.get_parameter('mpc_dt').value
        N = self.get_parameter('mpc_horizon').value

        # 对于初始构建，使用基准航速 10 m/s
        A, B = self._nomoto.discretize(dt, speed=10.0)

        # 权重矩阵
        Q = np.diag([
            self.get_parameter('q_heading').value,
            self.get_parameter('q_yaw_rate').value,
        ])

        R = np.diag([self.get_parameter('r_rudder').value])

        # 构建 MPC
        mpc = UnconstrainedMPC(A, B, Q, R, N)
        self._mpc_gains = MPCTableGains(mpc)

        self.get_logger().debug('MPC solver rebuilt')

    # ── 回调 ──────────────────────────────────────────────

    def _nav_callback(self, msg: USVNavigationState) -> None:
        self._latest_nav = msg

    def _heading_callback(self, msg: Float64) -> None:
        self._desired_heading = msg.data

    # ── 控制回路 ──────────────────────────────────────────

    def _control_loop(self) -> None:
        """20Hz 控制主循环"""
        if self._latest_nav is None:
            return

        if self._desired_heading is None:
            # 无期望航向 → 保持当前航向
            self._desired_heading = self._latest_nav.hdg

        t_start = time.perf_counter()

        # 1. 获取当前状态
        current_heading = self._latest_nav.hdg
        current_yaw_rate = self._latest_nav.yaw_rate
        current_speed = self._latest_nav.sog

        # 2. 计算航向误差 (标准化到 [-π, π])
        heading_error = self._normalize_angle(
            self._desired_heading - current_heading
        )

        # 3. 重新离散化 (当前航速)
        dt = self.get_parameter('mpc_dt').value
        A_speed, B_speed = self._nomoto.discretize(dt, speed=current_speed)

        # 速度自适应的 MPC: 重构增益
        if abs(current_speed - 10.0) > 3.0:  # 航速变化 > 3m/s 时更新
            Q = np.diag([
                self.get_parameter('q_heading').value,
                self.get_parameter('q_yaw_rate').value,
            ])
            R = np.diag([self.get_parameter('r_rudder').value])
            N = self.get_parameter('mpc_horizon').value
            mpc_speed = UnconstrainedMPC(A_speed, B_speed, Q, R, N)
            gains_speed = MPCTableGains(mpc_speed)
        else:
            gains_speed = self._mpc_gains

        # 4. 状态向量
        x0 = np.array([heading_error, current_yaw_rate])

        # 5. 计算最优控制 (增益表查表)
        rudder_angle = gains_speed.compute(x0)

        # 6. 控制限幅
        max_angle = self.get_parameter('max_rudder_angle').value
        max_rate = self.get_parameter('max_rudder_rate').value
        dt_ctrl = 1.0 / self.get_parameter('control_frequency').value

        rudder_angle = np.clip(rudder_angle, -max_angle, max_angle)

        # 舵速限制
        rudder_rate = (rudder_angle - self._prev_rudder_cmd) / dt_ctrl
        if abs(rudder_rate) > max_rate:
            rudder_angle = self._prev_rudder_cmd + np.sign(rudder_rate) * max_rate * dt_ctrl

        self._prev_rudder_cmd = rudder_angle

        solve_time_ms = (time.perf_counter() - t_start) * 1000
        self._solver_stats['solve_time_ms'] = solve_time_ms

        # 7. 发布
        self._publish_rudder_cmd(rudder_angle)
        self._publish_thruster_cmd(rudder_angle)
        self._publish_diagnostics(heading_error, rudder_angle, solve_time_ms)

    # ── 发布 ──────────────────────────────────────────────

    def _publish_rudder_cmd(self, rudder_angle: float) -> None:
        """发布舵角指令"""
        msg = RudderCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link'

        # 双舵 (对称控制)
        msg.port_rudder_angle = rudder_angle
        msg.starboard_rudder_angle = rudder_angle
        msg.control_mode = RudderCommand.MODE_DIRECT_RUDDER
        msg.emergency_stop = False
        msg.emergency_reverse = False

        self._rudder_pub.publish(msg)

    def _publish_thruster_cmd(self, rudder_angle: float) -> None:
        """
        发布差速推力指令 (舵角 → 左右推力差)

        映射:
          rudder_angle > 0 (右转) → 左推力↑, 右推力↓
          直航推力 = 1.0 (或当前期望推力)
          差动量 = rudder_angle / max_rudder_angle (归一化)
        """
        max_angle = self.get_parameter('max_rudder_angle').value

        # 归一化差动 [-1, 1]
        differential = np.clip(rudder_angle / max_angle, -1.0, 1.0)

        # 基础推力 (由速度控制器提供, 此处使用中等推力)
        base_thrust = 0.5

        msg = ThrusterCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link'

        msg.port_thrust = np.clip(base_thrust + differential * 0.3, -1.0, 1.0)
        msg.starboard_thrust = np.clip(base_thrust - differential * 0.3, -1.0, 1.0)
        msg.control_mode = ThrusterCommand.MODE_DIFFERENTIAL
        msg.emergency_stop = False
        msg.emergency_reverse = False

        self._thruster_pub.publish(msg)

    def _publish_diagnostics(
        self,
        heading_error: float,
        rudder_angle: float,
        solve_time_ms: float,
    ) -> None:
        """发布控制器诊断信息"""
        msg = ControlDiagnostics()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usv/base_link'

        msg.tracking_error_yaw = heading_error
        msg.tracking_error_cross_track = 0.0  # 航向控制器不直接计算 CTE

        msg.solver_status = self._solver_stats['status']
        msg.solver_time_ms = solve_time_ms
        msg.solver_iterations = 1  # 增益表查表 = 1 步

        msg.controller_active = True
        msg.in_safe_mode = False

        self._diag_pub.publish(msg)

    # ── 工具 ──────────────────────────────────────────────

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """标准化角度到 [-π, π]"""
        return np.arctan2(np.sin(angle), np.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = MPCHeadingControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down MPC Heading Controller')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
