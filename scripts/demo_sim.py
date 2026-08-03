#!/usr/bin/env python3
"""
H-7 USV 实时仿真 v2

策略：Gazebo 静态场景（水面+船+浮标）+ Python 实时 2D 可视化
解决：不再用 gz model CLI（不可靠），改为 Python 动画 + Gazebo 双窗口

用法：
  python3 scripts/demo_sim.py              # 交互 (双窗口)
  python3 scripts/demo_sim.py --no-gazebo  # 仅可视化
"""

import os, math, time, sys, signal, subprocess, argparse
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation


# ═══════════════════════════════════════════
class SimUSV:
    def __init__(self, x=0, y=-50): self.x=x;self.y=y;self.hdg=0.0;self.spd=4.0;self.yr=0.0
    def step(self, rud, thr, dt=0.05):
        ru=np.clip(rud,-np.deg2rad(30),np.deg2rad(30));th=np.clip(thr,-0.3,1.0)
        self.yr+=(-self.yr+0.5*ru)/0.8*dt; self.hdg+=self.yr*dt
        self.hdg=math.atan2(math.sin(self.hdg),math.cos(self.hdg))
        thrust=th*45000; res=50*self.spd+150*self.spd**2
        self.spd+=(thrust-res)/2000*dt; self.spd=max(0.5,self.spd)
        self.x+=self.spd*math.cos(self.hdg)*dt; self.y+=self.spd*math.sin(self.hdg)*dt
        return ru,th

class PDHeading:
    def __init__(self,kp=1.2,kd=0.6): self.kp=kp;self.kd=kd
    def compute(self,he,yr): return np.clip(self.kp*he-self.kd*yr,-0.524,0.524)

class SpeedCtrl:
    def __init__(self): self.kp=500;self.ki=80;self.Dl=50;self.Dq=150;self.KT=45000;self.I=0
    def compute(self,vd,v,dt):
        e=vd-v;self.I+=e*dt;self.I=np.clip(self.I,-3,3)
        ff=(self.Dl*vd+self.Dq*vd**2)/self.KT;fb=(self.kp*e+self.ki*self.I)/self.KT
        return np.clip(ff+fb,-0.3,1.0)


# ═══════════════════════════════════════════
def start_gazebo():
    """启动 Gazebo 静态场景"""
    world = os.path.expanduser('~/usv_h7/src/usv_environment/worlds/usv_test_world.world')
    if not os.path.exists(world):
        return None
    env = {**os.environ, 'DISPLAY': ':0',
           'GAZEBO_PLUGIN_PATH': '/opt/ros/humble/lib',
           'LD_LIBRARY_PATH': '/opt/ros/humble/lib:'+os.environ.get('LD_LIBRARY_PATH','')}
    return subprocess.Popen(['gazebo', world], env=env,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# ═══════════════════════════════════════════
class LiveVisual:
    def __init__(self, wp, obs):
        self.fig=plt.figure(figsize=(10,6),dpi=72,facecolor='#0a0a1a')
        gs=self.fig.add_gridspec(1,2,width_ratios=[3,1])

        # 左: 航行场景
        self.ax=self.fig.add_subplot(gs[0]); self.ax.set_facecolor('#0a1628')
        self.ax.set_xlim(-60,360); self.ax.set_ylim(-100,350)
        self.ax.set_aspect('equal'); self.ax.grid(True,alpha=0.15,color='#4488cc')
        self.ax.set_xlabel('East [m]',color='#4488cc')
        self.ax.set_ylabel('North [m]',color='#4488cc')
        self.ax.set_title('H-7 USV Autonomous Obstacle Avoidance',color='#88ccff',fontsize=13,fontweight='bold')

        # 航点
        wpx=[w[0] for w in wp]; wpy=[w[1] for w in wp]
        self.ax.plot(wpy,wpx,'c--',lw=1.5,alpha=0.4); self.ax.scatter(wpy,wpx,c='cyan',s=50,marker='*',zorder=5)
        for i,(wx,wy,_) in enumerate(wp):
            self.ax.annotate(f'WP{i+1}',(wy+5,wx+5),color='cyan',fontsize=8)

        # 障碍物
        for ox,oy,ol,ow,label in obs:
            rect=patches.Rectangle((oy-ow/2,ox-ol/2),ow,ol,lw=1.5,ec='#ff6644',fc='#ff4411',alpha=0.35,zorder=3)
            self.ax.add_patch(rect)
            self.ax.text(oy,ox-ol/2-10,label,color='#ff6644',fontsize=7,ha='center',fontweight='bold')

        self.traj_line,=self.ax.plot([],[],'#00ff88',lw=1.5,alpha=0.8,label='Trajectory')
        self.usv_bdy=None; self.usv_arrow=None; self.det_circle=None
        self.scan_scatter=None
        self.ax.legend(loc='upper right',fontsize=7,facecolor='#0a1628',edgecolor='#335577',labelcolor='#88ccff')

        # 右: 面板
        self.ax2=self.fig.add_subplot(gs[1]); self.ax2.set_facecolor('#0a1628')
        self.ax2.set_xlim(0,10); self.ax2.set_ylim(0,10)
        self.ax2.axis('off')
        self.txt=self.ax2.text(0.5,0.95,'',transform=self.ax2.transAxes,fontfamily='monospace',
                               fontsize=9,color='#88ff88',va='top',ha='center')
        self.evt=self.ax2.text(0.5,0.05,'',transform=self.ax2.transAxes,fontfamily='monospace',
                               fontsize=10,color='#ffaa44',va='bottom',ha='center')

        self.traj_x=[];self.traj_y=[];self.cpa_hist=[]

    def update(self, usv, tgt_y, cur_wp, wp, dh, he, rud, thr, cpa, risk, t):
        self.traj_x.append(usv.x); self.traj_y.append(usv.y)

        # 轨迹
        if len(self.traj_x)>1:
            self.traj_line.set_data(self.traj_y,self.traj_x)
        # 尾迹递减
        if len(self.traj_x)>20:
            for i in range(max(0,len(self.traj_x)-20),len(self.traj_x)-1):
                a=0.1+0.6*(i-(len(self.traj_x)-20))/20
                sw=0.5+2*(i-(len(self.traj_x)-20))/20
                self.ax.plot([self.traj_y[i],self.traj_y[i+1]],[self.traj_x[i],self.traj_x[i+1]],
                            color='#00ff88',lw=sw,alpha=a)

        # USV 三角形
        h=usv.hdg; L,W=7,2.4; ch,sh=math.cos(h),math.sin(h)
        c=np.array([[-L/2,-W/2],[-L/2,W/2],[L/2+1.5,0]])
        R=np.array([[ch,-sh],[sh,ch]]); r=c@R.T
        rx,ry=r[:,0]+usv.x,r[:,1]+usv.y
        if self.usv_bdy: self.usv_bdy.remove()
        self.usv_bdy=patches.Polygon(list(zip(ry,rx)),closed=True,
            fc='#00aaff',ec='#00ccff',lw=1.5,alpha=0.9,zorder=10)
        self.ax.add_patch(self.usv_bdy)

        # 期望航向箭头
        al=18
        self.ax.annotate('',xy=(usv.y+al*math.sin(dh),usv.x+al*math.cos(dh)),
                        xytext=(usv.y,usv.x),arrowprops=dict(arrowstyle='->',color='yellow',lw=1.5,alpha=0.5))

        # 目标船
        tgt_color = '#ff4444' if risk>=3 else '#ffaa44' if risk>=2 else '#aaaaaa'
        tg_rect = patches.Rectangle((-18,tgt_y-45),36,45,lw=1.5,ec=tgt_color,fc=tgt_color,alpha=0.4,zorder=4)
        self.ax.add_patch(tg_rect)
        from datetime import datetime
        tag = f'SHIP CPA={cpa:.0f}m' if cpa<150 else f'SHIP {cpa:.0f}m'
        self.ax.text(20,tgt_y+25,tag,color=tgt_color,fontsize=8,fontweight='bold')

        # 感知圈
        if self.det_circle: self.det_circle.remove()
        self.det_circle=patches.Circle((usv.y,usv.x),180,fill=False,color='#226688',lw=1,ls='--',alpha=0.3)
        self.ax.add_patch(self.det_circle)

        # 模拟 LiDAR 扫描
        if cpa<250:
            angles=np.linspace(-np.pi/3,np.pi/3,30)
            scan_x=usv.x+np.cos(usv.hdg+angles)*np.random.uniform(80,cpa,30)
            scan_y=usv.y+np.sin(usv.hdg+angles)*np.random.uniform(80,cpa,30)
            if self.scan_scatter: self.scan_scatter.remove()
            self.scan_scatter=self.ax.scatter(scan_y,scan_x,c='#00ff44',s=3,alpha=0.5,marker='.')

        # 信息面板
        risk_names={0:'SAFE',1:'LOW',2:'MED',3:'HIGH',4:'DANGER'}
        wx,wy,wspd=wp[cur_wp] if cur_wp<len(wp) else wp[-1]
        lines=[
            f'╔══════════════════╗',
            f'║ TIME:  {t:5.1f}s      ║',
            f'║ SPD:   {usv.spd/0.5144:5.1f}kn    ║',
            f'║ HDG:   {np.rad2deg(usv.hdg):6.1f}°     ║',
            f'║ TGT: → {np.rad2deg(dh):6.1f}°     ║',
            f'║ ERR:   {np.rad2deg(he):5.1f}°     ║',
            f'║ RUD:   {np.rad2deg(rud):5.1f}°     ║',
            f'║ THR:   {thr*100:5.0f}%     ║',
            f'║ CPA:   {cpa:5.0f}m    ║',
            f'║ WP:    {cur_wp+1}/{len(wp)}         ║',
            f'║ RISK: {risk_names[risk]}  ║',
            f'╚══════════════════╝',
        ]
        self.txt.set_text('\n'.join(lines))

        # 事件
        events=[]
        if cpa<60: events.append('!! 避碰! 右急转!')
        elif cpa<120: events.append('!! 接近中 - 准备避让')
        elif risk==0 and cur_wp>0: events.append('OK 避让完成')
        if t<3: events.append('>> 自主航行中...')
        self.evt.set_text('\n'.join(events[-2:]))

        return []


# ═══════════════════════════════════════════
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-gazebo', action='store_true', help='Skip Gazebo')
    parser.add_argument('--save', nargs='?', const='usv_sim.mp4', help='Save to MP4')
    args = parser.parse_args()

    # 启动 Gazebo (可选)
    gz_pid = None
    if not args.no_gazebo:
        gz_pid = start_gazebo()
        if gz_pid:
            print('📺 Gazebo 3D 窗口: 检查 Windows 桌面')
            time.sleep(6)
        else:
            print('⚠️  Gazebo 启动失败，仅二维可视化')
    else:
        print('📺 仅二维可视化 (--no-gazebo)')

    # 场景
    wps=[(300,0,28),(300,250,22),(100,250,18)]
    # 目标船挡在正前方 80m
    obs=[(80,-5,90,20,'CONTAINER\nSHIP')]
    usv=SimUSV(0,-50); hdg=PDHeading(); spd=SpeedCtrl()
    cur_wp=0; dt=0.05; tgt_y=45; tgt_spd=6.0; tgt_x=-5

    viz = LiveVisual(wps, obs)
    total=0; last_sec=-1

    print('\n' + '='*55)
    print('  H-7 USV 自主避障仿真')
    print('='*55)
    print(f'  🚤 USV: (0,-50) → WP1(300,0) → WP2(300,250) → WP3(100,250)')
    print(f'  🚢 货船: (80,-5), 90m集装箱船, 南行12kn')
    print(f'  📡 PD航向 + PI航速 + COLREGS避碰')
    print(f'{"─"*55}')
    hdr=f'{"Time":>4} {"X":>7} {"Y":>7} {"Hdg°":>6} {"Spd":>4}kn {"CPA":>5}m {"WP":>2} {"Err°":>5} {"Rud°":>5} {"Risk":>6}'
    print(hdr)
    print(f'{"─"*55}')

    def simulate(frame):
        nonlocal cur_wp, total, last_sec, tgt_y

        # 加速: 每帧跑4步物理
        for _ in range(4):
            total+=dt
            tgt_y-=tgt_spd*dt

            if cur_wp>=len(wps):
                return viz.update(usv,tgt_y,cur_wp,wps,usv.hdg,0,0,0,999,0,total)

            wx,wy,wspd=wps[cur_wp]
            dw=math.hypot(wx-usv.x,wy-usv.y)
            if dw<10: cur_wp+=1
            if cur_wp>=len(wps): break

            dh=math.atan2(wy-usv.y,wx-usv.x)
            tspd=wspd*0.5144
            cpa=math.hypot(usv.x-tgt_x,usv.y-tgt_y)

            risk=0
            if cpa<30: risk=4
            elif cpa<60: risk=3
            elif cpa<110: risk=2
            elif cpa<180: risk=1

            # COLREGS Rule 14
            if risk>=3: dh+=np.deg2rad(55); tspd*=0.25
            elif risk==2: dh+=np.deg2rad(25); tspd*=0.5
            elif risk==1: dh+=np.deg2rad(8); tspd*=0.85

            he=math.atan2(math.sin(dh-usv.hdg),math.cos(dh-usv.hdg))
            rud=hdg.compute(he,usv.yr)
            thr=spd.compute(tspd,usv.spd,dt)
            rud_c,_=usv.step(rud,thr,dt)

        # 终端日志
        sec=int(total)
        if sec!=last_sec:
            last_sec=sec
            risk_names={0:'SAFE',1:'LOW',2:'MED',3:'HIGH',4:'DANGER'}
            print(f'{sec:>4}s {usv.x:>7.1f} {usv.y:>7.1f} {np.rad2deg(usv.hdg):>6.1f} '
                  f'{usv.spd/0.5144:>4.1f} {cpa:>5.0f} {cur_wp+1:>2} '
                  f'{np.rad2deg(he):>5.1f} {np.rad2deg(rud_c):>5.1f} {risk_names[risk]:>6}')

        if cpa<25: print(f'  ⚡⚠  DANGER ZONE!  CPA={cpa:.0f}m')

        return viz.update(usv,tgt_y,cur_wp,wps,dh,he,rud_c,thr,cpa,risk,total)

    # 动画参数
    fps_display = 12
    dur = 30  # 秒
    n_frames = int(dur * fps_display)
    ani = FuncAnimation(viz.fig, simulate, frames=n_frames,
                        interval=1000//fps_display, blit=False, repeat=False,
                        cache_frame_data=False)

    if args.save:
        print(f'\n  Encoding MP4 ({n_frames} frames)...')
        ani.save(args.save, writer='ffmpeg', fps=fps_display, dpi=72, bitrate=1500)
        print(f'  已保存: {args.save}')
    else:
        try: plt.get_current_fig_manager().window.state('zoomed')
        except: pass
        plt.show()

    if gz_pid: gz_pid.terminate()
    print(f'\n  仿真结束. 最终: ({usv.x:.0f},{usv.y:.0f}) hdg={np.rad2deg(usv.hdg):.0f}° spd={usv.spd/0.5144:.1f}kn')


if __name__ == '__main__':
    main()
