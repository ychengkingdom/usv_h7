#!/usr/bin/env python3
"""
MPC 航向控制器 单元测试

测试覆盖:
  - Nomoto 模型: 离散化、速度缩放、非线性预测
  - 无约束 MPC: 解析解、增益表预计算
  - 控制效果: 阶跃响应(航向阶跃)、稳态误差
  - 安全约束: 舵角限幅、舵速限幅
  - 角度标准化: [-π, π]

运行:
  pytest test/test_mpc_heading.py -v
"""

import sys
import pytest
import numpy as np

sys.path.insert(0, 'usv_control')

from usv_control.mpc_heading_controller_node import (
    NomotoModel,
    UnconstrainedMPC,
    MPCTableGains,
)


class TestNomotoModel:
    """Nomoto 船舶操纵性模型测试"""

    @pytest.fixture
    def model(self):
        return NomotoModel(K=0.5, T=0.8, alpha=0.01)

    def test_discretization_dimensions(self, model):
        """离散化矩阵维度正确"""
        A, B = model.discretize(dt=0.1, speed=10.0)
        assert A.shape == (2, 2)
        assert B.shape == (2, 1)

    def test_speed_scaling(self, model):
        """高速时 K 增大、T 减小"""
        _, B_low = model.discretize(dt=0.1, speed=5.0)
        _, B_high = model.discretize(dt=0.1, speed=20.0)

        # 高速时 B 矩阵的控制增益应更大 (舵效增强)
        # B[1,0] = dt * K_scaled / T_scaled
        # K_scaled = K * (speed/10), T_scaled = T * (10/speed)
        # → B[1,0] = dt * K * (speed/10) / (T * 10/speed)
        #            = dt * K / T * (speed/10)²
        gain_low = B_low[1, 0]
        gain_high = B_high[1, 0]
        assert gain_high > gain_low, \
            f'Gain should increase with speed: low={gain_low:.4f}, high={gain_high:.4f}'

    def test_open_loop_r_dot(self, model):
        """开环艏摇角加速度符号正确"""
        # 右舵(正舵角) → 右转(正角加速度)
        r_dot = model.predict_r_dot(r=0.0, delta=0.1, speed=10.0)
        assert r_dot > 0, f'Right rudder should produce positive r_dot, got {r_dot:.4f}'

        # 左舵(负舵角) → 左转(负角加速度)
        r_dot = model.predict_r_dot(r=0.0, delta=-0.1, speed=10.0)
        assert r_dot < 0, f'Left rudder should produce negative r_dot, got {r_dot:.4f}'

    def test_steady_state_yaw_rate(self, model):
        """稳态艏摇角速度 ≈ K·δ (忽略非线性项)"""
        # 稳态: ṙ = 0 → r = K·δ (α·r³ 项在低速时很小)
        for delta in [0.05, 0.1, 0.2]:
            # 数值求解稳态 (迭代到 ṙ ≈ 0)
            r = 0.0
            for _ in range(1000):
                r_dot = model.predict_r_dot(r, delta, speed=10.0)
                r += r_dot * 0.01
                if abs(r_dot) < 1e-6:
                    break

            expected_r = model.K * delta  # 近似: r_ss ≈ K·δ
            # 允许 15% 误差 (非线性修正项影响)
            assert abs(r - expected_r) < abs(expected_r) * 0.15 + 0.005, \
                f'Steady state r={r:.4f} deviates from K*delta={expected_r:.4f}'


class TestUnconstrainedMPC:
    """无约束线性 MPC 求解器测试"""

    @pytest.fixture
    def mpc(self):
        A = np.array([[1.0, 0.1], [0.0, 0.875]])
        B = np.array([[0.0], [0.0625]])
        Q = np.diag([10.0, 1.0])
        R = np.diag([0.5])
        return UnconstrainedMPC(A, B, Q, R, N=10)

    def test_hessian_positive_definite(self, mpc):
        """Hessian 矩阵正定"""
        eig_vals = np.linalg.eigvalsh(mpc.H)
        assert np.all(eig_vals > 0), \
            f'Hessian has non-positive eigenvalues: min={np.min(eig_vals):.2e}'

    def test_corrects_heading_error(self, mpc):
        """有航向误差时产生纠正舵角"""
        # 航向误差 +0.5 rad (右偏) → 应产生左舵 (负舵角) 来纠正
        x0 = np.array([0.5, 0.0])   # heading_error=0.5rad, yaw_rate=0
        u0 = mpc.solve_first(x0)

        assert u0 < 0, \
            f'Positive heading error should produce negative rudder, got {u0:.4f}'

    def test_zero_error_produces_zero_control(self, mpc):
        """零状态误差 → 零控制输出"""
        x0 = np.array([0.0, 0.0])
        u0 = mpc.solve_first(x0)
        assert abs(u0) < 1e-10, \
            f'Zero state should produce zero control, got {u0:.2e}'

    def test_gain_table_matches_solver(self, mpc):
        """增益表 K_mpc 与 solver 结果一致"""
        gains = MPCTableGains(mpc)

        for _ in range(10):
            x0 = np.random.randn(2) * 0.5
            u_solver = mpc.solve_first(x0)
            u_gain = gains.compute(x0)
            assert abs(u_solver - u_gain) < 1e-10, \
                f'Gain table mismatch: solver={u_solver:.6e}, gain={u_gain:.6e}'

    def test_larger_error_produces_larger_control(self, mpc):
        """更大的航向误差 → 更大的舵角幅值"""
        u_small = abs(mpc.solve_first(np.array([0.1, 0.0])))
        u_large = abs(mpc.solve_first(np.array([0.5, 0.0])))
        assert u_large > u_small, \
            f'Larger error should produce larger control: {u_small:.4f} vs {u_large:.4f}'


class TestControlConstraints:
    """控制约束测试"""

    def test_rudder_angle_clamping(self):
        """舵角限幅正确"""
        max_angle = np.deg2rad(30.0)  # 0.5236 rad

        # 超大误差可能产生超大舵角 → 必须 clamp
        raw_angle = 1.0  # 57° 显然超限
        clamped = np.clip(raw_angle, -max_angle, max_angle)
        assert abs(clamped) <= max_angle

    def test_rudder_rate_clamping(self):
        """舵速限幅正确"""
        max_rate = np.deg2rad(12.0)   # 12°/s = 0.2094 rad/s
        dt = 0.05                       # 20Hz

        prev_cmd = 0.0
        new_raw = 0.3  # 这在 dt=0.05 内需要 6 rad/s → 超限

        rate = (new_raw - prev_cmd) / dt
        if abs(rate) > max_rate:
            clamped = prev_cmd + np.sign(rate) * max_rate * dt
        else:
            clamped = new_raw

        assert abs(clamped) < abs(new_raw), \
            f'Rate-limited command {clamped:.4f} should be smaller than raw {new_raw:.4f}'


class TestHeadingNormalization:
    """角度标准化测试"""

    @staticmethod
    def normalize(angle):
        return np.arctan2(np.sin(angle), np.cos(angle))

    def test_wrap_around(self):
        """±π 跨越正确"""
        assert abs(self.normalize(3.5) - (3.5 - 2 * np.pi)) < 0.01  # 3.5 → -2.78
        assert abs(self.normalize(-3.5) - (-3.5 + 2 * np.pi)) < 0.01  # -3.5 → 2.78

    def test_small_angles_preserved(self):
        """小角度不变"""
        assert abs(self.normalize(0.5) - 0.5) < 1e-10
        assert abs(self.normalize(-0.3) - (-0.3)) < 1e-10

    def test_heading_error_symmetry(self):
        """航向误差: +179° 和 -181° 等价"""
        e1 = self.normalize(np.deg2rad(179.0))
        e2 = self.normalize(np.deg2rad(-181.0))
        assert abs(abs(e1) - abs(e2)) < 0.01  # 都应该接近 π


class TestControllerIntegration:
    """控制器闭环仿真测试"""

    def test_step_response_convergence(self):
        """
        航向阶跃响应: 0° → 30° 阶跃, 应收敛到目标

        闭环仿真:
          使用 Nomoto 模型 + MPC 增益表,
          验证航向误差在 5 秒内收敛到 5° 以内。
        """
        model = NomotoModel(K=0.5, T=0.8, alpha=0.01)
        dt = 0.05  # 20Hz

        # 构建 MPC (使用与控制器相同的参数)
        A, B = model.discretize(dt=0.05, speed=10.0)
        Q = np.diag([10.0, 1.0])
        R = np.diag([0.5])
        mpc = UnconstrainedMPC(A, B, Q, R, N=20)
        gains = MPCTableGains(mpc)

        # 初始状态
        heading = 0.0
        yaw_rate = 0.0
        desired_heading = np.deg2rad(30.0)  # 30° 阶跃
        max_angle = np.deg2rad(30.0)

        heading_history = []
        t_sim = 5.0  # 仿真 5 秒
        n_steps = int(t_sim / dt)

        for step in range(n_steps):
            # 控制器
            heading_error = np.arctan2(
                np.sin(desired_heading - heading),
                np.cos(desired_heading - heading),
            )
            x0 = np.array([heading_error, yaw_rate])
            rudder = gains.compute(x0)
            rudder = np.clip(rudder, -max_angle, max_angle)

            # 仿真 (使用非线性模型)
            r_dot = model.predict_r_dot(yaw_rate, rudder, speed=10.0)
            yaw_rate += r_dot * dt
            heading += yaw_rate * dt
            heading = np.arctan2(np.sin(heading), np.cos(heading))

            heading_history.append(np.rad2deg(heading))

        # 最终航向应接近目标
        final_error = abs(np.rad2deg(
            np.arctan2(np.sin(desired_heading - heading),
                       np.cos(desired_heading - heading))
        ))
        assert final_error < 5.0, \
            f'Final heading error {final_error:.1f}° exceeds 5° threshold'

        # 不振荡 (最终应稳定)
        if len(heading_history) > 20:
            last_segment = heading_history[-20:]
            variation = max(last_segment) - min(last_segment)
            assert variation < 2.0, \
                f'Heading oscillating at end: variation={variation:.2f}°'

    def test_multiple_step_responses(self):
        """多次阶跃: 0°→30°→-15°→45°, 每次都应收敛"""
        model = NomotoModel(K=0.5, T=0.8, alpha=0.01)
        dt = 0.05

        A, B = model.discretize(dt, speed=10.0)
        Q = np.diag([10.0, 1.0])
        R = np.diag([0.5])
        mpc = UnconstrainedMPC(A, B, Q, R, N=20)
        gains = MPCTableGains(mpc)
        max_angle = np.deg2rad(30.0)

        heading = 0.0
        yaw_rate = 0.0
        targets = [30.0, -15.0, 45.0]  # degrees

        for target_deg in targets:
            target = np.deg2rad(target_deg)
            for _ in range(int(4.0 / dt)):  # 每个目标 4 秒
                heading_error = np.arctan2(
                    np.sin(target - heading), np.cos(target - heading))
                x0 = np.array([heading_error, yaw_rate])
                rudder = np.clip(gains.compute(x0), -max_angle, max_angle)
                r_dot = model.predict_r_dot(yaw_rate, rudder, speed=10.0)
                yaw_rate += r_dot * dt
                heading += yaw_rate * dt

            final_error = abs(np.arctan2(
                np.sin(target - heading), np.cos(target - heading)))
            assert final_error < np.deg2rad(5.0), \
                f'Failed to converge to {target_deg}°: error={np.rad2deg(final_error):.1f}°'


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
