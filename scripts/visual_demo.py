#!/usr/bin/env python3
"""
H-7 USV 避障动态可视化演示

生成实时动画，展示:
  - USV 自主航行 (蓝色艇体 + 艏向箭头)
  - 目标船 (灰色, 静态)
  - LiDAR 点云 (绿色散点) + Radar 目标 (红色十字)
  - MPC 航向控制 → 避碰机动 (右转, COLREGS Rule 14)
  - 航点序列 + 轨迹线
  - 速度表 / 舵角表 / 距离表

输出: usv_obstacle_avoidance_demo.mp4 (60 秒)
      也可以交互显示 (去掉 --save 即可)

用法:
  python3 scripts/visual_demo.py              # 交互窗口
  python3 scripts/visual_demo.py --save        # 保存 mp4
  python3 scripts/visual_demo.py --save --duration 120  # 120秒
"""

import math
import sys
import argparse
from typing import List, Tuple, Optional

import numpy as np
# 延迟 backend 选择 (解析 args 后)
import matplotlib
import matplotlib.pyplot as plt
from matplotlib import font_manager

# 使用中文字体 (Noto Sans CJK) — 在 backend 选择前完成
_cjk_fonts = [f for f in font_manager.findSystemFonts() if 'noto' in f.lower() and 'cjk' in f.lower()]
if _cjk_fonts:
    _prop = font_manager.FontProperties(fname=_cjk_fonts[0])
    matplotlib.rcParams['font.family'] = _prop.get_name()
else:
    matplotlib.rcParams['font.family'] = 'sans-serif'
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch
from matplotlib.lines import Line2D


# ═══════════════════════════════════════════════════════════
#  H-7 USV 运动模型 (简化 3DOF)
# ═══════════════════════════════════════════════════════════

class USVModel:
    """H-7 高速无人艇 3DOF 运动模型"""
    def __init__(self):
        self.x = 0.0          # North [m]
        self.y = 0.0          # East  [m]
        self.heading = 0.0    # rad, 0=North
        self.speed = 10.0    # m/s (~20kn) start at cruise speed
        self.yaw_rate = 0.0   # rad/s

        # Nomoto 参数 (H-7 校准值)
        self.K = 0.5
        self.T = 0.8
        # 阻力模型
        self.D_lin = 50.0
        self.D_quad = 150.0
        self.mass = 2000.0
        self.K_T = 45000.0

        self.rudder = 0.0
        self.throttle = 0.0
        self.rudder_history = []
        self.speed_history = []

    def step(self, rudder_angle: float, throttle: float, dt: float = 0.1):
        r_clamped = np.clip(rudder_angle, -np.deg2rad(30), np.deg2rad(30))
        t_clamped = np.clip(throttle, -0.3, 1.0)
        self.rudder = r_clamped
        self.throttle = t_clamped

        # 艏摇动力学
        r_dot = (-self.yaw_rate + self.K * r_clamped) / self.T
        self.yaw_rate += r_dot * dt
        self.heading += self.yaw_rate * dt
        self.heading = math.atan2(math.sin(self.heading), math.cos(self.heading))

        # 速度动力学
        thrust = t_clamped * self.K_T
        resistance = self.D_lin * self.speed + self.D_quad * self.speed**2
        if self.speed < 0.01 and t_clamped < 0.01:
            resistance = 0
        accel = (thrust - resistance) / self.mass
        self.speed += accel * dt
        self.speed = max(0, self.speed)

        # 运动学
        self.x += self.speed * math.cos(self.heading) * dt
        self.y += self.speed * math.sin(self.heading) * dt

        self.rudder_history.append(np.rad2deg(r_clamped))
        self.speed_history.append(self.speed / 0.5144)


# ═══════════════════════════════════════════════════════════
#  MPC 航向控制器 (增益表)
# ═══════════════════════════════════════════════════════════

class MPCController:
    def __init__(self, K=0.5, T=0.8, dt=0.1, N=15):
        A = np.array([[1.0, dt], [0.0, 1.0 - dt/T]])
        B = np.array([[0.0], [dt * K / T]])
        Q = np.diag([15.0, 1.0])
        R = np.diag([0.3])

        nx, nu = 2, 1
        Phi = np.zeros((N*nx, nx))
        Gamma = np.zeros((N*nx, N*nu))
        A_pow = np.eye(nx)
        from scipy.linalg import block_diag
        for k in range(N):
            A_pow = A_pow @ A
            Phi[k*nx:(k+1)*nx, :] = A_pow
            for j in range(k+1):
                Gamma[k*nx:(k+1)*nx, j*nu:(j+1)*nu] = np.linalg.matrix_power(A, k-j) @ B

        Qbar = block_diag(*([Q]*N))
        Rbar = block_diag(*([R]*N))
        H = Gamma.T @ Qbar @ Gamma + Rbar
        F = Gamma.T @ Qbar @ Phi
        K_full = -np.linalg.solve(H, F)
        self.K_mpc = K_full[:nu, :]

    def compute(self, heading_err: float, yaw_rate: float) -> float:
        return float(self.K_mpc @ np.array([heading_err, yaw_rate]))


class SpeedController:
    def __init__(self):
        self.kp = 800.0; self.ki = 120.0; self.K_T = 45000.0
        self.D_lin = 50.0; self.D_quad = 150.0
        self.integral = 0.0

    def compute(self, v_des: float, v_curr: float, dt: float) -> float:
        err = v_des - v_curr
        self.integral += err * dt
        self.integral = np.clip(self.integral, -5.0, 5.0)
        res = self.D_lin * v_des + self.D_quad * v_des**2
        ff = res / self.K_T
        fb = (self.kp * err + self.ki * self.integral) / self.K_T
        return np.clip(ff + fb, -0.3, 1.0)


# ═══════════════════════════════════════════════════════════
#  感知模拟 (LiDAR + Radar + AIS)
# ═══════════════════════════════════════════════════════════

class SensorSim:
    def __init__(self, obstacles: List[Tuple[float, float, float, float, str]]):
        """
        obstacles: list of (north, east, length, width, label)
        """
        self.obstacles = obstacles

    def get_lidar_points(self, usv: USVModel, max_range=200.0) -> np.ndarray:
        """模拟 LiDAR 点云 (USV 坐标系)"""
        points = []
        for ox, oy, ol, ow, _ in self.obstacles:
            dx = ox - usv.x
            dy = oy - usv.y
            cos_h = math.cos(-usv.heading)
            sin_h = math.sin(-usv.heading)
            tx = dx * cos_h - dy * sin_h
            ty = dx * sin_h + dy * cos_h
            dist = math.sqrt(tx**2 + ty**2)
            if dist > max_range:
                continue
            # 障碍物表面采样
            for _ in range(30):
                px = tx + np.random.normal(0, ol/6)
                py = ty + np.random.normal(0, ow/6)
                pz = 1.0 + np.random.normal(0, 0.3)
                points.append([px, py, pz])
        # 水面噪声
        for _ in range(15):
            r = np.random.uniform(10, max_range)
            a = np.random.uniform(-np.pi, np.pi)
            points.append([r*math.cos(a), r*math.sin(a), -0.5 + np.random.normal()])

        return np.array(points) if points else np.empty((0,3))

    def get_radar_targets(self, usv: USVModel, max_range=8000.0) -> List[dict]:
        targets = []
        for ox, oy, ol, ow, label in self.obstacles:
            dx = ox - usv.x; dy = oy - usv.y
            dist = math.sqrt(dx**2 + dy**2)
            if dist > max_range:
                continue
            bearing = math.atan2(dy, dx) - usv.heading
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            targets.append({
                'range': dist + np.random.normal(0, 3),
                'bearing': bearing + np.random.normal(0, 0.03),
                'intensity': 35 + np.random.normal(0, 4),
                'label': label
            })
        return targets

    def get_closest_distance(self, usv: USVModel) -> float:
        """USV 到最近障碍物的距离"""
        min_d = float('inf')
        for ox, oy, ol, ow, _ in self.obstacles:
            d = math.sqrt((ox-usv.x)**2 + (oy-usv.y)**2) - (ol+ow)/4
            if d < min_d:
                min_d = d
        return min_d


# ═══════════════════════════════════════════════════════════
#  可视化
# ═══════════════════════════════════════════════════════════

class Visualizer:
    def __init__(self, waypoints, obstacles, save_path=None, duration=60):
        self.waypoints = waypoints
        self.obstacles = obstacles
        self.save_path = save_path
        self.duration = duration

        # 历史轨迹
        self.traj_x = []; self.traj_y = []
        self.heading_history = []
        self.lidar_history = []  # 存最近帧的 LiDAR 点
        self.radar_history = []  # 存最近帧的 Radar 目标
        self.dist_history = []
        self.time_history = []

        # 创建图形
        self.fig = plt.figure(figsize=(16, 9), dpi=100)
        self.fig.patch.set_facecolor('#0a0a1a')

        # 主视图 (航行场景)
        self.ax_main = self.fig.add_axes([0.05, 0.12, 0.58, 0.82])
        self.ax_main.set_facecolor('#0a1628')
        self.ax_main.set_xlim(-50, 600)
        self.ax_main.set_ylim(-80, 500)
        self.ax_main.set_aspect('equal')
        self.ax_main.grid(True, alpha=0.15, color='#4488cc')
        self.ax_main.tick_params(colors='#4488cc', labelsize=8)
        self.ax_main.set_xlabel('East [m]', color='#4488cc')
        self.ax_main.set_ylabel('North [m]', color='#4488cc')
        self.ax_main.set_title('H-7 USV 自主避障航行', color='#88ccff', fontsize=14, fontweight='bold')

        # 航点
        wp_x = [w[0] for w in waypoints]
        wp_y = [w[1] for w in waypoints]
        self.ax_main.plot(wp_y, wp_x, 'c--', linewidth=1.5, alpha=0.5, label='Path')
        self.ax_main.scatter(wp_y, wp_x, c='cyan', s=40, marker='*', zorder=4,
                            edgecolors='white', linewidths=0.5, label='Waypoints')
        for i, (wx, wy, _) in enumerate(waypoints):
            self.ax_main.annotate(f'WP{i+1}', (wy+5, wx+5), color='cyan', fontsize=7)

        # 障碍物
        for ox, oy, ol, ow, label in self.obstacles:
            rect = patches.Rectangle(
                (oy-ow/2, ox-ol/2), ow, ol,
                linewidth=1.5, edgecolor='#ff6644', facecolor='#ff4411',
                alpha=0.3, zorder=3
            )
            self.ax_main.add_patch(rect)
            self.ax_main.text(oy, ox-ol/2-8, label, color='#ff6644', fontsize=7,
                             ha='center', fontweight='bold')

        # USV 图形
        self.usv_body = None
        self.usv_arrow = None
        self.traj_line = None
        self.lidar_scatter = None
        self.radar_markers = []

        # 感知圈 (LiDAR 范围)
        self.detection_circle = Circle((0, 0), 200, fill=False, color='#226688',
                                       linewidth=1, linestyle='--', alpha=0.4)
        self.ax_main.add_patch(self.detection_circle)

        # --- 仪表面板 ---
        # 速度表
        self.ax_speed = self.fig.add_axes([0.68, 0.65, 0.12, 0.22], polar=True)
        self.ax_speed.set_facecolor('#0a1628')
        self.ax_speed.set_theta_zero_location('N')
        self.ax_speed.set_theta_direction(-1)
        self.ax_speed.set_thetagrids([0, 45, 90, 135, 180], labels=['0','10','20','30','40'], fontsize=7, color='#88ccff')
        self.ax_speed.set_rgrids([0.3, 0.6, 0.9], labels=[], color='#334466')
        self.ax_speed.set_title('SPEED [kn]', color='#88ccff', fontsize=9, pad=15)
        self.speed_needle = None

        # 舵角表
        self.ax_rudder = self.fig.add_axes([0.82, 0.65, 0.12, 0.22], polar=True)
        self.ax_rudder.set_facecolor('#0a1628')
        self.ax_rudder.set_theta_zero_location('N')
        self.ax_rudder.set_theta_direction(-1)
        self.ax_rudder.set_thetagrids([60, 90, 120], labels=['R20','0','L20'], fontsize=7, color='#ffaa44')
        self.ax_rudder.set_rgrids([0.3, 0.6, 0.9], labels=[], color='#334466')
        self.ax_rudder.set_title('RUDDER [°]', color='#ffaa44', fontsize=9, pad=15)
        self.rudder_needle = None

        # 距离/状态文本
        self.ax_status = self.fig.add_axes([0.66, 0.35, 0.30, 0.20])
        self.ax_status.set_facecolor('#0a1628')
        self.ax_status.set_xticks([]); self.ax_status.set_yticks([])
        for spine in self.ax_status.spines.values():
            spine.set_color('#335577')

        self.status_text = self.ax_status.text(0.05, 0.85, '', transform=self.ax_status.transAxes,
            fontfamily='monospace', fontsize=9, color='#88ff88', verticalalignment='top')
        self.event_text = self.ax_status.text(0.05, 0.15, '', transform=self.ax_status.transAxes,
            fontfamily='monospace', fontsize=8, color='#ffaa44', verticalalignment='top')

        # 时间轴 (距离+航速)
        self.ax_timeline = self.fig.add_axes([0.66, 0.08, 0.30, 0.18])
        self.ax_timeline.set_facecolor('#0a1628')
        self.ax_timeline.set_xlim(0, duration)
        self.ax_timeline.set_ylim(0, 120)
        self.ax_timeline.tick_params(colors='#4488cc', labelsize=7)
        self.ax_timeline.set_xlabel('Time [s]', color='#4488cc', fontsize=8)
        self.ax_timeline.set_ylabel('Dist [m] / Spd [kn]', color='#4488cc', fontsize=8)
        self.ax_timeline.grid(True, alpha=0.15, color='#4488cc')
        for spine in self.ax_timeline.spines.values():
            spine.set_color('#335577')

        # 安全距离阈值线
        self.ax_timeline.axhline(y=50, color='#ff4444', linewidth=1, linestyle='--', alpha=0.5, label='50m SAFE')
        self.dist_line = None
        self.speed_line = None

        # 图例
        self.ax_main.legend(loc='upper right', fontsize=7, facecolor='#0a1628',
                           edgecolor='#335577', labelcolor='#88ccff')

    def update(self, frame_data):
        """每帧更新"""
        usv = frame_data['usv']
        sensors = frame_data['sensors']
        t = frame_data['time']
        heading_err = frame_data['heading_err']
        rudder = frame_data['rudder']
        throttle = frame_data['throttle']
        desired_heading = frame_data['desired_heading']
        collision_risk = frame_data['collision_risk']

        # 轨迹
        self.traj_x.append(usv.x)
        self.traj_y.append(usv.y)
        self.time_history.append(t)

        # LiDAR
        lidar_pts = sensors.get_lidar_points(usv)
        if len(lidar_pts) > 0:
            cos_h = math.cos(usv.heading)
            sin_h = math.sin(usv.heading)
            world_x = usv.x + lidar_pts[:,0] * cos_h - lidar_pts[:,1] * sin_h
            world_y = usv.y + lidar_pts[:,0] * sin_h + lidar_pts[:,1] * cos_h
            mask = lidar_pts[:,2] > 0.3  # 高于水面
            self.lidar_history = [(world_x, world_y, mask)]

        # Radar
        radar_targets = sensors.get_radar_targets(usv)
        self.radar_history = [
            (usv.x + rt['range'] * math.cos(rt['bearing'] + usv.heading),
             usv.y + rt['range'] * math.sin(rt['bearing'] + usv.heading),
             rt['label'])
            for rt in radar_targets
        ]

        # 最近距离
        min_dist = sensors.get_closest_distance(usv)
        self.dist_history.append(min_dist)

        # --- 重绘主视图 ---
        # 轨迹
        if len(self.traj_x) > 1:
            if self.traj_line:
                self.traj_line.set_data(self.traj_y, self.traj_x)
            else:
                self.traj_line, = self.ax_main.plot(
                    self.traj_y, self.traj_x, color='#00ff88', linewidth=1.5,
                    alpha=0.7, label='Trajectory')

        # LiDAR 散点
        if self.lidar_history:
            for wx, wy, mask in self.lidar_history[:1]:
                if self.lidar_scatter:
                    self.lidar_scatter.remove()
                above = mask
                self.lidar_scatter = self.ax_main.scatter(
                    wy[above], wx[above], c='#00ff44', s=5, alpha=0.5, marker='.',
                    label='LiDAR' if not hasattr(self, '_lidar_label') else ''
                )
                if not hasattr(self, '_lidar_label'):
                    self._lidar_label = True
                if np.any(~above):
                    self.ax_main.scatter(
                        wy[~above], wx[~above], c='#444444', s=2, alpha=0.3, marker='.'
                    )

        # Radar 标记
        for m in self.radar_markers:
            m.remove()
        self.radar_markers = []
        for rx, ry, rlabel in self.radar_history[-5:]:
            m, = self.ax_main.plot(ry, rx, 'rx', markersize=8, markeredgewidth=1.5)
            self.radar_markers.append(m)

        # USV 船体 (三角形)
        h = usv.heading
        L = 7.0  # 7m 艇体
        W = 2.4
        cos_h, sin_h = math.cos(h), math.sin(h)
        corners = np.array([
            [-L/2, -W/2], [-L/2, W/2], [L/2+1, 0]
        ])
        R = np.array([[cos_h, -sin_h], [sin_h, cos_h]])
        rotated = corners @ R.T
        rx = rotated[:, 0] + usv.x
        ry = rotated[:, 1] + usv.y

        if self.usv_body:
            self.usv_body.set_xy(list(zip(ry, rx)))
        else:
            self.usv_body = patches.Polygon(
                list(zip(ry, rx)), closed=True,
                facecolor='#00aaff', edgecolor='#00ccff', linewidth=1.5, alpha=0.85, zorder=10
            )
            self.ax_main.add_patch(self.usv_body)

        # 航向箭头 (desired heading)
        arr_len = 25
        self.ax_main.quiver(
            usv.y, usv.x,
            arr_len * math.sin(desired_heading),
            arr_len * math.cos(desired_heading),
            color='yellow', width=0.003, headwidth=6, headlength=8,
            alpha=0.6, zorder=8, label='_'
        )

        # 感知圈位置
        self.detection_circle.center = (usv.y, usv.x)

        # 尾迹
        if len(self.traj_x) > 30:
            recent_x = np.array(self.traj_x[-30:])
            recent_y = np.array(self.traj_y[-30:])
            for i in range(len(recent_x)-1):
                alpha = 0.1 + 0.5 * i/len(recent_x)
                self.ax_main.plot(
                    [recent_y[i], recent_y[i+1]], [recent_x[i], recent_x[i+1]],
                    color='#00ff88', linewidth=0.5 + 2*i/len(recent_x), alpha=alpha
                )

        # --- 速度表 ---
        speed_kn = usv.speed / 0.5144
        self.ax_speed.clear()
        self.ax_speed.set_facecolor('#0a1628')
        theta = np.linspace(0, np.pi, 100)
        for level, color in [(40, '#ff3333'), (30, '#ffaa00'), (20, '#44aa44')]:
            t_range = np.linspace(0, np.pi * level/40, 30)
            self.ax_speed.fill_between(t_range, 0, 0.9, alpha=0.08, color=color)
        self.ax_speed.set_thetagrids([0, 30, 60, 90, 120, 150, 180],
                                      labels=['0','5','10','15','20','30','40'],
                                      fontsize=7, color='#88ccff')
        self.ax_speed.set_rgrids([], [])
        self.ax_speed.set_title(f'{speed_kn:.1f} kn', color='#00ff88' if speed_kn < 30 else '#ffaa00',
                                fontsize=11, pad=18, fontweight='bold')
        needle_angle = np.pi * (1 - min(speed_kn, 40) / 40)
        self.ax_speed.plot([needle_angle, needle_angle], [0, 0.85],
                          color='#00ff88', linewidth=2.5)

        # --- 舵角表 ---
        rudder_deg = np.rad2deg(usv.rudder)
        self.ax_rudder.clear()
        self.ax_rudder.set_facecolor('#0a1628')
        self.ax_rudder.set_thetagrids([30, 45, 60, 75, 90, 105, 120, 135, 150],
                                       labels=['L30','L15','0','','0','','R15','','R30'],
                                       fontsize=7, color='#ffaa44')
        self.ax_rudder.set_rgrids([], [])
        self.ax_rudder.set_title(f'{rudder_deg:.1f}°', color='#ffaa44', fontsize=11, pad=18, fontweight='bold')
        rudder_needle_angle = np.pi/2 - np.clip(rudder_deg/30 * np.pi/2, -np.pi/2, np.pi/2)
        self.ax_rudder.plot([rudder_needle_angle, rudder_needle_angle], [0, 0.85],
                           color='#ffaa44', linewidth=2.5)

        # --- 状态面板 ---
        risk_colors = {0: '#88ff88', 1: '#ffff44', 2: '#ffaa44', 3: '#ff4444', 4: '#ff0000'}
        risk_labels = {0: 'SAFE', 1: 'LOW', 2: 'MEDIUM', 3: 'HIGH', 4: 'IMMINENT'}
        risk_color = risk_colors.get(collision_risk, '#88ff88')
        risk_label = risk_labels.get(collision_risk, '?')

        status_lines = [
            f"█ TIME: {t:5.1f}s",
            f"█ POS:  N={usv.x:6.1f}m  E={usv.y:6.1f}m",
            f"█ HDG: {np.rad2deg(usv.heading):6.1f}°  → {np.rad2deg(desired_heading):6.1f}°",
            f"█ SPD: {speed_kn:5.1f} kn  (target {frame_data['target_spd']:.0f} kn)",
            f"█ ERR: {np.rad2deg(heading_err):5.1f}°",
            f"█ CPA: {min_dist:5.0f}m  >  50m SAFE",
            f"█ RISK: {risk_label}",
        ]
        self.status_text.set_text('\n'.join(status_lines))

        # --- 事件面板 ---
        events = []
        if min_dist < 200 and not hasattr(self, '_warning_triggered'):
            events.append('⚠  TARGET DETECTED - ENTERING AVOIDANCE')
            self._warning_triggered = True
        if min_dist < 100:
            events.append(f'⚡ CPA={min_dist:.0f}m  COLREGS RULE 14: TURN STARBOARD')
        if min_dist < 50:
            events.append('🔴 DANGER! EMERGENCY EVASION!')
        if t > 10 and not events:
            events.append('▶  EN ROUTE - AUTONOMOUS NAVIGATION')
        if t < 5:
            events.append('▶  INITIALIZING...')
        self.event_text.set_text('\n'.join(events[-3:]))

        # --- 时间轴 (CPA + 航速) ---
        self.ax_timeline.clear()
        self.ax_timeline.set_facecolor('#0a1628')
        self.ax_timeline.set_xlim(0, self.duration)
        self.ax_timeline.set_ylim(0, 120)
        self.ax_timeline.tick_params(colors='#4488cc', labelsize=7)
        self.ax_timeline.grid(True, alpha=0.15, color='#4488cc')
        self.ax_timeline.axhline(y=50, color='#ff4444', linewidth=1, linestyle='--', alpha=0.5)
        self.ax_timeline.text(self.duration*0.85, 52, '50m SAFE', color='#ff4444', fontsize=6, alpha=0.6)

        if len(self.time_history) > 1:
            self.ax_timeline.fill_between(
                self.time_history, 0, self.dist_history,
                alpha=0.15, color='#ffaa44'
            )
            self.ax_timeline.plot(
                self.time_history, self.dist_history,
                color='#ffaa44', linewidth=1.5, label='CPA'
            )
            # 航速线
            spd_kn_history = [s for s in usv.speed_history] if hasattr(self, '_speed_start_idx') else usv.speed_history
            if len(spd_kn_history) > 1:
                self.ax_timeline.plot(
                    self.time_history[:len(spd_kn_history)], spd_kn_history,
                    color='#00ff88', linewidth=1, alpha=0.6, label='Speed'
                )
        self.ax_timeline.legend(loc='upper right', fontsize=6, facecolor='#0a1628',
                               edgecolor='#335577', labelcolor='#88ccff')

        return []  # 动画不需要返回 artist 列表


# ═══════════════════════════════════════════════════════════
#  主仿真
# ═══════════════════════════════════════════════════════════

def run():
    parser = argparse.ArgumentParser(description='H-7 USV Obstacle Avoidance Demo')
    parser.add_argument('--save', nargs='?', const='usv_avoidance_demo.mp4', default=None,
                        help='Save to MP4 instead of interactive (optionally specify path)')
    parser.add_argument('--duration', type=int, default=60, help='Simulation duration [s] (max 120)')
    args, _ = parser.parse_known_args()
    if args.save:
        matplotlib.use('Agg')  # 保存模式: 无头渲染
    else:
        matplotlib.use('TkAgg')  # 交互模式
    args = parser.parse_args()

    duration = min(args.duration, 120)
    dt = 0.05  # 20 Hz simulation
    total_steps = int(duration / dt)

    # 场景: USV 从原点出发，目标船挡在正前方 ~100m
    waypoints = [
        (400, 50, 30.0),     # WP1: 北偏东, 30kn
        (400, 350, 25.0),    # WP2: 向东
        (100, 350, 20.0),    # WP3: 返回
    ]

    obstacles = [
        (75, 5, 90, 20, 'CONTAINER SHIP'),     # 正前方~75m, 必碰航线
    ]

    usv = USVModel()
    sensors = SensorSim(obstacles)
    mpc = MPCController(K=0.5, T=0.8, dt=0.05, N=20)
    speed_ctrl = SpeedController()

    current_wp = 0
    viz = Visualizer(waypoints, obstacles, save_path=args.save, duration=duration)

    print("=" * 60)
    print("  H-7 USV 自主避障可视化演示")
    print("=" * 60)
    print(f"  场景: 3 航点 + {len(obstacles)} 障碍物")
    print(f"  时长: {duration}s @ 20Hz")
    print(f"  控制器: MPC Heading + PI Speed")
    for ox, oy, _, _, label in obstacles:
        print(f"    障碍物: {label.strip()} @ ({ox}, {oy})")
    print()

    frame_data = {}

    def sim_step(frame_idx):
        nonlocal current_wp

        t = frame_idx * dt

        if current_wp >= len(waypoints):
            return []

        wx, wy, wspd = waypoints[current_wp]
        dist_to_wp = math.sqrt((wx - usv.x)**2 + (wy - usv.y)**2)

        if dist_to_wp < 12.0:
            current_wp += 1
            if current_wp >= len(waypoints):
                print(f"  ✓ ALL WAYPOINTS REACHED at t={t:.1f}s")
                return []

        desired_h = math.atan2(wy - usv.y, wx - usv.x)
        target_spd = wspd * 0.5144  # kn → m/s

        # 碰撞风险判定
        min_dist = sensors.get_closest_distance(usv)
        collision_risk = 0
        if min_dist < 25:
            collision_risk = 4  # IMMEDIATE — 紧急右满舵
        elif min_dist < 55:
            collision_risk = 3  # HIGH — 大幅右转+减速
        elif min_dist < 120:
            collision_risk = 2  # MEDIUM — 中幅右转
        elif min_dist < 220:
            collision_risk = 1  # LOW — 小幅右偏

        # COLREGS Rule 14 避碰: 目标在正前方 → 右转
        if collision_risk >= 3:
            desired_h += np.deg2rad(55)   # 紧急右转 55°
            target_spd *= 0.3              # 急减速至 30%
        elif collision_risk == 2:
            desired_h += np.deg2rad(30)   # 中幅右转 30°
            target_spd *= 0.5              # 减速至 50%
        elif collision_risk == 1:
            desired_h += np.deg2rad(12)   # 小幅右转
            target_spd *= 0.8              # 略微减速

        heading_err = math.atan2(
            math.sin(desired_h - usv.heading),
            math.cos(desired_h - usv.heading)
        )

        rudder = mpc.compute(heading_err, usv.yaw_rate)
        throttle = speed_ctrl.compute(target_spd, usv.speed, dt)
        usv.step(rudder, throttle, dt)

        frame_data['usv'] = usv
        frame_data['sensors'] = sensors
        frame_data['time'] = t
        frame_data['heading_err'] = heading_err
        frame_data['rudder'] = rudder
        frame_data['throttle'] = throttle
        frame_data['desired_heading'] = desired_h
        frame_data['target_spd'] = wspd
        frame_data['collision_risk'] = collision_risk

        return viz.update(frame_data)

    # 动画
    frame_interval = int(dt * 1000 * 0.25)  # 实时×4 加速显示
    n_frames = total_steps // 4  # 每 4 步渲染一帧

    print(f"  渲染: {n_frames} 帧 @ {frame_interval}ms interval")
    print(f"  {'保存到 ' + args.save if args.save else '交互窗口 (关闭窗口退出)'}")

    ani = FuncAnimation(
        viz.fig, sim_step,
        frames=n_frames,
        interval=frame_interval,
        blit=False,
        repeat=False
    )

    if args.save:
        save_path = args.save
        print(f"\n  编码 MP4... (可能需要 1-2 分钟)")
        ani.save(save_path, writer='ffmpeg', fps=20, dpi=100, bitrate=2000)
        print(f"  已保存: {save_path}")
    else:
        mng = plt.get_current_fig_manager()
        try:
            mng.window.state('zoomed')
        except:
            pass
        plt.show()

    # 统计
    final_dist = math.sqrt((waypoints[-1][0]-usv.x)**2 + (waypoints[-1][1]-usv.y)**2)
    closest = min(viz.dist_history) if viz.dist_history else float('inf')
    print(f"\n  结果: 航点={current_wp}/{len(waypoints)}, "
          f"最近CPA={closest:.0f}m, 终点距={final_dist:.0f}m")


if __name__ == '__main__':
    run()
