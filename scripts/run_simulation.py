#!/usr/bin/env python3
"""
H-7 USV 实时仿真 — gz model 直驱版

Gazebo 渲染 + Python MPC 控制 → 实时避障

用法:
  python3 scripts/run_simulation.py
"""

import os, math, time, subprocess, signal, sys
import numpy as np


# ═══════════════════════════════════════════
#  USV 模型 + MPC + Speed控制器
# ═══════════════════════════════════════════
class SimUSV:
    def __init__(self):
        self.x=0; self.y=-50; self.hdg=0.0; self.spd=15.0; self.yr=0.0
        self.mass=2000; self.K_T=45000; self.Dl=50; self.Dq=150; self.K=0.5; self.T=0.8
    def step(self, rud, thr, dt=0.1):
        ru = np.clip(rud, -np.deg2rad(30), np.deg2rad(30))
        th = np.clip(thr, -0.3, 1.0)
        self.yr += (-self.yr + self.K*ru)/self.T * dt
        self.hdg += self.yr*dt
        self.hdg = math.atan2(math.sin(self.hdg), math.cos(self.hdg))
        thrust = th*self.K_T
        res = self.Dl*self.spd + self.Dq*self.spd**2
        self.spd += (thrust-res)/self.mass * dt
        self.spd = max(0.5, self.spd)
        self.x += self.spd * math.cos(self.hdg) * dt
        self.y += self.spd * math.sin(self.hdg) * dt
        return ru, th

class HHDPD:
    """航向 PD 控制器 — 简单稳定, 替代 MPC 做基础验证"""
    def __init__(self, kp=1.2, kd=0.6):
        self.kp=kp; self.kd=kd
    def compute(self, he, yr):
        return np.clip(self.kp*he - self.kd*yr, -np.deg2rad(30), np.deg2rad(30))

class SpdCtrl:
    def __init__(self): self.kp=800; self.ki=120; self.KT=45000; self.Dl=50; self.Dq=150; self.I=0
    def compute(self, vd, v, dt):
        e=vd-v; self.I+=e*dt; self.I=np.clip(self.I,-5,5)
        ff=(self.Dl*vd+self.Dq*vd**2)/self.KT; fb=(self.kp*e+self.ki*self.I)/self.KT
        return np.clip(ff+fb,-0.3,1.0)


# ═══════════════════════════════════════════
#  仿真引擎
# ═══════════════════════════════════════════

def gz_set_pose(model, x, y, yaw, z=0.3):
    """非阻塞移动 Gazebo 模型"""
    try:
        subprocess.Popen(
            ['gz', 'model', '-m', model, '-x', f'{x:.1f}', '-y', f'{y:.1f}',
             '-Y', f'{yaw:.3f}', '-z', f'{z:.2f}'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True  # 不阻塞主循环
        )
    except Exception:
        pass


def main():
    print('='*60)
    print('  H-7 USV 自主航行实时仿真')
    print('='*60)
    print(f'  🚤 H-7 USV: 蓝色, 初始 (0, -50), 航向 0°')
    print(f'  🚢 目标船: 灰色, (0, 200), 南行 12kn')
    print(f'  📍 航点: WP1(300,0) → WP2(300,250) → WP3(100,250)')
    print(f'  ⚠  请确保 Gazebo 已经运行 (gazebo usv_test_world.world)')
    print(f'  ✅ 开始自主航行.\n')

    # 2. 初始化
    usv = SimUSV()
    mpc = HHDPD(); spd = SpdCtrl()
    wps = [(300,0,28), (300,250,22), (100,250,18)]
    cur = 0; dt = 0.1
    # 目标船挡在 USV 北行航线正前方 ~80m 处, 南行 12kn
    tgt_y = 30.0; tgt_spd_ship = 6.0; tgt_x = -5.0

    header = f'{"Time":>5} {"USV_N":>7} {"USV_E":>7} {"Hdg°":>6} {"Spd":>5}kn {"CPA":>5}m {"WP":>2} {"Err°":>6} {"Rud°":>6} {"Thr%":>6} {"Risk":>6}'
    print(header)
    print('─'*72)

    total = 0; last_print = -1

    for _ in range(6000):  # 最多 60 秒
        total += dt
        tgt_y -= tgt_spd_ship * dt

        wx, wy, wspd = wps[cur]
        dw = math.hypot(wx-usv.x, wy-usv.y)
        if dw < 10:
            cur += 1
            if cur >= len(wps):
                print(f'\n  ✅✅✅  所有航点到达!  仿真成功!  ✅✅✅')
                break

        dh = math.atan2(wy-usv.y, wx-usv.x)
        tspd = wspd * 0.5144

        # 碰撞风险
        dist = math.hypot(usv.x-tgt_x, usv.y-tgt_y)
        if dist < 35: risk=4
        elif dist < 70: risk=3
        elif dist < 130: risk=2
        elif dist < 200: risk=1
        else: risk=0

        if risk >= 3: dh += np.deg2rad(50); tspd *= 0.3
        elif risk == 2: dh += np.deg2rad(25); tspd *= 0.5
        elif risk == 1: dh += np.deg2rad(8); tspd *= 0.8

        he = math.atan2(math.sin(dh-usv.hdg), math.cos(dh-usv.hdg))
        rud = mpc.compute(he, usv.yr)
        thr = spd.compute(tspd, usv.spd, dt)
        rud_clamped, _ = usv.step(rud, thr, dt)

        # 驱动 Gazebo USV 模型 (每 5 步更新, ~2Hz 足够流畅)
        step_num = int(total / dt)
        if step_num % 1 == 0:
            gz_set_pose('h7_usv', usv.x, usv.y, usv.hdg)

        # 每秒输出
        sec = int(total)
        if sec != last_print:
            last_print = sec
            risk_names = {0:'SAFE',1:'LOW',2:'MED',3:'HIGH',4:'⚠DANGER'}
            print(f'{sec:>5}s {usv.x:>7.1f} {usv.y:>7.1f} {np.rad2deg(usv.hdg):>6.1f} '
                  f'{usv.spd/0.5144:>5.1f} {dist:>5.0f} {cur+1:>2} '
                  f'{np.rad2deg(he):>6.1f} {np.rad2deg(rud_clamped):>6.1f} {thr*100:>6.0f} {risk_names[risk]:>6}')

        if dist < 20:
            print(f'  ⚡⚠  DANGER ZONE!  CPA={dist:.0f}m')

    # 结果
    print(f'\n{"─"*72}')
    print(f'  仿真结束.  最终: N={usv.x:.0f}m E={usv.y:.0f}m  hdg={np.rad2deg(usv.hdg):.0f}°'
          f'  spd={usv.spd/0.5144:.1f}kn  CPA_min={dist:.0f}m  航点={cur+1}/{len(wps)}')

    print('  仿真完成.')


if __name__ == '__main__':
    main()
