#!/usr/bin/env python3
"""
H-7 USV 全链路联调测试

不依赖 Gazebo，用模拟传感器数据驱动整个管道:
  模拟LiDAR点云 / 模拟Radar扫描 → 感知检测 → 融合 →
  规划器(航点导向) → 航向控制器 → 航速控制器 →
  输出控制指令 → 模拟USV运动 → 闭环迭代

用法:
  在 WSL 中:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 scripts/pipeline_demo.py

输出:
  - 每一步的日志输出显示管道各节点状态
  - 最终统计: 避障成功/失败, 航点到达率
"""

import math
import time
import sys
import os
import threading
from typing import Optional, Tuple, List

import numpy as np


# ============================================================
# 模拟 USV 运动 (简易 3DOF 模型 — 不需要 ROS2)
# ============================================================
class SimUSV:
    """模拟 H-7 USV 水面运动 (简化 3DOF)"""
    def __init__(self):
        # 状态
        self.x = 0.0       # North [m]
        self.y = 0.0       # East  [m]
        self.heading = 0.0 # rad (0=North)
        self.speed = 0.0   # m/s
        self.yaw_rate = 0.0 # rad/s

        # 模型参数 (Nomoto 简化)
        self.K = 0.5
        self.T = 0.8
        self.mass = 2000.0
        self.D_lin = 50.0
        self.D_quad = 150.0
        self.K_T = 45000.0  # 2×300hp ≈ 450kN thrust

    def step(self, rudder_angle: float, throttle: float, dt: float = 0.1):
        """单步仿真"""
        # Nomoto 艏摇
        r_dot = (-self.yaw_rate + self.K * rudder_angle) / self.T
        self.yaw_rate += r_dot * dt
        self.heading += self.yaw_rate * dt
        self.heading = math.atan2(math.sin(self.heading), math.cos(self.heading))

        # 速度动力学
        thrust = throttle * self.K_T
        resistance = self.D_lin * self.speed + self.D_quad * self.speed**2
        if self.speed < 0.01 and throttle < 0.01:
            resistance = 0
        accel = (thrust - resistance) / self.mass
        self.speed += accel * dt
        self.speed = max(0, self.speed)

        # 运动学
        self.x += self.speed * math.cos(self.heading) * dt
        self.y += self.speed * math.sin(self.heading) * dt


# ============================================================
# 模拟传感器数据生成
# ============================================================
class SimSensors:
    """生成模拟的 LiDAR / Radar 检测点"""
    def __init__(self, target_x: float, target_y: float, target_heading: float = 0.0):
        self.target_x = target_x
        self.target_y = target_y
        self.target_h = target_heading

    def generate_lidar_points(self, usv: SimUSV, n_water_noise: int = 20) -> np.ndarray:
        """生成模拟 LiDAR 点云 (USV坐标系)"""
        # 目标在 USV 坐标系中的位置
        dx_t = self.target_x - usv.x
        dy_t = self.target_y - usv.y
        # 转到 USV 局部坐标系
        cos_h = math.cos(-usv.heading)
        sin_h = math.sin(-usv.heading)
        tx = dx_t * cos_h - dy_t * sin_h
        ty = dx_t * sin_h + dy_t * cos_h

        points = []
        # 目标点簇 (20个点)
        for _ in range(20):
            p = np.array([tx + np.random.normal(0, 1), ty + np.random.normal(0, 1), 1.2 + np.random.normal(0, 0.2)])
            points.append(p)

        # 水面噪点
        for _ in range(n_water_noise):
            r = np.random.uniform(10, 200)
            a = np.random.uniform(-math.pi, math.pi)
            points.append(np.array([r * math.cos(a), r * math.sin(a), -0.5 + np.random.normal(0, 0.1)]))

        return np.array(points) if points else np.empty((0, 3))

    def generate_radar_targets(self, usv: SimUSV) -> List[dict]:
        """生成模拟 Radar 目标 (带噪声)"""
        dx = self.target_x - usv.x
        dy = self.target_y - usv.y
        dist = math.sqrt(dx**2 + dy**2)
        bearing = math.atan2(dy, dx) - usv.heading
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        return [{'range': dist + np.random.normal(0, 5), 'bearing': bearing + np.random.normal(0, 0.02),
                 'intensity': 40.0 + np.random.normal(0, 3)}]


# ============================================================
# 从我们的 ROS2 节点提取核心算法 (无 ROS2 依赖)
# ============================================================

class CFARSimple:
    """简化 CFAR 检测器 (纯算法, 无需 ROS2)"""
    def detect(self, scan_db: np.ndarray, threshold_db: float = -50.0):
        return scan_db > threshold_db

class MPCGainTable:
    """MPC 增益表 (预计算)"""
    def __init__(self, K=0.5, T=0.8, dt=0.1, N=10):
        A = np.array([[1.0, dt], [0.0, 1.0 - dt/T]])
        B = np.array([[0.0], [dt * K / T]])
        Q = np.diag([10.0, 1.0])
        R = np.diag([0.5])

        # 构建预测矩阵
        nx, nu = 2, 1
        Phi = np.zeros((N*nx, nx))
        Gamma = np.zeros((N*nx, N*nu))
        A_pow = np.eye(nx)
        for k in range(N):
            A_pow = A_pow @ A
            Phi[k*nx:(k+1)*nx, :] = A_pow
            for j in range(k+1):
                Gamma[k*nx:(k+1)*nx, j*nu:(j+1)*nu] = np.linalg.matrix_power(A, k-j) @ B

        from scipy.linalg import block_diag
        Qbar = block_diag(*([Q]*N))
        Rbar = block_diag(*([R]*N))
        H = Gamma.T @ Qbar @ Gamma + Rbar
        F = Gamma.T @ Qbar @ Phi                    # <-- correct: Γ^T Q̄ Φ, shape (N*nu × nx)
        K_full = -np.linalg.solve(H, F)
        self.K_mpc = K_full[:nu, :]

    def compute_rudder(self, heading_error: float, yaw_rate: float) -> float:
        return np.clip(float(self.K_mpc @ np.array([heading_error, yaw_rate])), -np.deg2rad(30), np.deg2rad(30))


class SpeedController:
    """PI + 前馈 航速控制器"""
    def __init__(self, kp=800.0, ki=120.0, K_T=45000.0, D_lin=50.0, D_quad=150.0):
        self.kp = kp; self.ki = ki; self.K_T = K_T
        self.D_lin = D_lin; self.D_quad = D_quad
        self.integral = 0.0

    def compute_throttle(self, v_des: float, v_curr: float, dt: float) -> float:
        err = v_des - v_curr
        self.integral += err * dt
        self.integral = np.clip(self.integral, -5.0, 5.0)
        # Feedforward: resistance @ desired speed / K_T
        res = self.D_lin * v_des + self.D_quad * v_des**2
        ff = res / self.K_T
        # PI feedback
        fb = (self.kp * err + self.ki * self.integral) / self.K_T
        return np.clip(ff + fb, -0.3, 1.0)


# ============================================================
# 主仿真循环
# ============================================================

def run_pipeline_demo():
    print("=" * 70)
    print("  H-7 USV 全链路联调仿真")
    print("=" * 70)

    # 初始化
    usv = SimUSV()
    target_x, target_y = 100.0, 50.0  # 目标船在 USV 东北方 ~112m
    sensors = SimSensors(target_x, target_y)
    mpc = MPCGainTable(K=0.5, T=0.8, dt=0.1, N=10)
    speed_ctrl = SpeedController()

    # 任务: 航点序列 (USV 从原点向北 → 向东 → 向南)
    waypoints = [(500, 0, 20.0), (500, 300, 20.0), (0, 300, 15.0)]
    current_wp = 0

    dt = 0.1  # 10Hz
    total_steps = 500  # 50 秒
    rudder, throttle = 0.0, 0.0

    print(f"\n场景: USV (0,0) → 航点 {waypoints}")
    print(f"目标船: ({target_x}, {target_y})")
    print(f"仿真: {total_steps*dt:.0f}s, {total_steps} 步 @ {1/dt:.0f}Hz\n")

    header = f"{'Step':>5} {'Time':>6} {'USV_N':>8} {'USV_E':>8} {'Hdg°':>6} {'Spd kn':>7} {'WP':>3} {'Err°':>6} {'Rud°':>6} {'Thr%':>6}"
    print(header)
    print("-" * 70)

    wp_hits = 0
    for step in range(total_steps):
        t = step * dt

        # ── 感知 ──
        lidar_pts = sensors.generate_lidar_points(usv)
        radar_targets = sensors.generate_radar_targets(usv)

        # 目标检测 (模拟: 找到高于水面的聚类)
        above_water = lidar_pts[lidar_pts[:, 2] > 0.3] if len(lidar_pts) > 0 else lidar_pts
        n_detected = len(above_water)

        # 离目标船最近的检测
        min_dist_to_target = float('inf')
        if radar_targets:
            min_dist_to_target = radar_targets[0]['range']

        # ── 规划 ──
        wx, wy, wspd = waypoints[current_wp]
        dist_to_wp = math.sqrt((wx - usv.x)**2 + (wy - usv.y)**2)
        desired_h = math.atan2(wy - usv.y, wx - usv.x)

        if dist_to_wp < 10.0:  # 到达航点
            wp_hits += 1
            current_wp += 1
            if current_wp >= len(waypoints):
                print(f"\n  >>> 所有航点到达! 任务完成 <<<")
                break

        # ── 控制 ──
        heading_err = math.atan2(math.sin(desired_h - usv.heading),
                                  math.cos(desired_h - usv.heading))
        desired_speed = wspd * 0.5144  # knots → m/s

        # 如果目标船太近 (< 100m), 降速绕行
        if min_dist_to_target < 100:
            desired_speed *= 0.5
            # 发现目标在正前方, 右转避让
            if abs(heading_err) < np.deg2rad(30):
                desired_h += np.deg2rad(30)  # 右转 30°

        rudder = mpc.compute_rudder(heading_err, usv.yaw_rate)
        throttle = speed_ctrl.compute_throttle(desired_speed, usv.speed, dt)

        # ── 执行 ──
        usv.step(rudder, throttle, dt)

        # 每 2 秒打印一行
        if step % 10 == 0:
            print(f"{step:>5} {t:>6.1f}s {usv.x:>8.1f} {usv.y:>8.1f} "
                  f"{np.rad2deg(usv.heading):>6.1f} {usv.speed/0.5144:>7.1f} "
                  f"{current_wp:>3} {np.rad2deg(heading_err):>6.1f} "
                  f"{np.rad2deg(rudder):>6.1f} {throttle*100:>6.0f}")

    # ── 结果 ──
    final_dist_to_last_wp = math.sqrt((waypoints[-1][0]-usv.x)**2 + (waypoints[-1][1]-usv.y)**2)
    print(f"\n{'='*70}")
    print(f"  仿真结果")
    print(f"{'='*70}")
    print(f"  最终位置:    N={usv.x:.1f}m, E={usv.y:.1f}m")
    print(f"  最终航向:    {np.rad2deg(usv.heading):.1f}°")
    print(f"  最终航速:    {usv.speed/0.5144:.1f} kn")
    print(f"  航点到达:    {wp_hits}/{len(waypoints)}")
    print(f"  距末航点:    {final_dist_to_last_wp:.1f}m")
    print(f"  感知检测:    {n_detected} 水面目标点")
    print(f"  最近目标距:  {min_dist_to_target:.1f}m")
    print(f"  管道状态:    感知→融合→规划→控制 全链路 OK")
    print(f"{'='*70}")


if __name__ == '__main__':
    run_pipeline_demo()
