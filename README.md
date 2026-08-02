# H-7 高速无人艇 (USV)

> **海国图智（上海）科技有限公司 自研产品**  
> 国内首款民用高速自主无人艇 | 7米级 | 40节+ | L2-L4自主航行

---

## 快速开始

### 环境要求
- Ubuntu 22.04 LTS
- ROS2 Humble Hawksbill
- Gazebo Harmonic
- Python 3.10+, C++17

### 克隆与构建
```bash
git clone <repo-url> usv_h7
cd usv_h7
docker-compose up -d          # 启动仿真环境（推荐）
# 或本地构建:
colcon build --symlink-install
source install/setup.bash
```

### 启动仿真
```bash
# 基础场景：开阔水域直线航行
ros2 launch usv_bringup simple_sim.launch.py

# 会遇场景：单船对遇
ros2 launch usv_bringup head_on_scenario.launch.py

# 发送任务航点
ros2 topic pub /usv/mission/waypoints geometry_msgs/msg/PoseArray \
  "{poses: [{position: {x: 500, y: 0}}, {position: {x: 1000, y: 200}}]}"
```

---

## 项目结构

```
usv_h7/
├── src/
│   ├── usv_msgs/              # 自定义ROS2消息定义
│   ├── usv_description/       # H-7 URDF/SDF模型
│   ├── usv_dynamics/          # 船舶动力学模型
│   ├── usv_sensors/           # 传感器仿真（虚拟传感器节点）
│   ├── usv_environment/       # 水面环境（波浪/风/流）
│   ├── usv_scenarios/         # 场景库（YAML配置+运行器）
│   ├── usv_perception/        # 感知算法
│   ├── usv_planning/          # 规划算法
│   ├── usv_control/           # 控制算法
│   ├── usv_bridge/            # ROS2↔Unity桥接
│   └── usv_tools/             # 工具脚本
├── .claude/agents/            # AI Agent角色定义
├── .github/workflows/         # CI/CD
├── Dockerfile                 # 仿真环境容器
└── docker-compose.yml
```

---

## 开发规范

本项目使用 **AI辅助研发** 模式：人类做架构决策与代码审查，AI Agent集群负责代码实现与测试。

- 编码规范: [`.cursorrules`](.cursorrules)
- Agent角色: [`.claude/agents/`](.claude/agents/)
- 仿真搭建: [公司产品/高速无人艇USV/仿真环境搭建指南.md](../公司产品/高速无人艇USV/仿真环境搭建指南.md)
- 艇型方案: [公司产品/高速无人艇USV/艇型方案论证草案.md](../公司产品/高速无人艇USV/艇型方案论证草案.md)
- 项目策划: [公司发展/自研项目_高速无人艇策划书_2026.md](../公司发展/自研项目_高速无人艇策划书_2026.md)

## 许可证

Proprietary — 海国图智（上海）科技有限公司 版权所有
