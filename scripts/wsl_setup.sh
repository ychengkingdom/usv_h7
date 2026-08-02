#!/bin/bash
# ============================================================
# H-7 USV WSL2 环境一键安装脚本
# 在 WSL Ubuntu-22.04 中执行: bash /mnt/d/YC/.../usv_h7/scripts/wsl_setup.sh
# ============================================================
set -e

echo "=== H-7 USV WSL2 环境安装 ==="
echo "时间: $(date)"
echo ""

# ── Step 1: 换清华镜像源 (加速) ──
echo "[1/8] 配置 APT 镜像源..."
sudo sed -i 's/archive.ubuntu.com/mirrors.tuna.tsinghua.edu.cn/g' /etc/apt/sources.list 2>/dev/null || true
sudo sed -i 's/security.ubuntu.com/mirrors.tuna.tsinghua.edu.cn/g' /etc/apt/sources.list 2>/dev/null || true
sudo apt update -qq
echo "   OK"

# ── Step 2: 安装基础依赖 ──
echo "[2/8] 安装基础工具..."
sudo apt install -y -qq curl gnupg lsb-release wget build-essential cmake git 2>&1 | tail -1
echo "   OK"

# ── Step 3: 安装 ROS2 Humble ──
echo "[3/8] 安装 ROS2 Humble..."
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update -qq
fi
sudo apt install -y -qq ros-humble-desktop python3-rosdep python3-colcon-common-extensions python3-rosdep 2>&1 | tail -3
echo "   OK"

# ── Step 4: 初始化 rosdep ──
echo "[4/8] 初始化 rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init 2>/dev/null || true
fi
rosdep update 2>&1 | tail -1
echo "   OK"

# ── Step 5: 安装 Gazebo Harmonic ──
echo "[5/8] 安装 Gazebo Harmonic..."
sudo apt install -y -qq gz-harmonic 2>&1 | tail -3
echo "   OK"

# ── Step 6: 安装 ROS2-Gazebo 桥接 ──
echo "[6/8] 安装 ROS-Gazebo 桥接..."
sudo apt install -y -qq ros-humble-ros-gzharmonic ros-humble-ros-gzharmonic-bridge 2>&1 | tail -3
echo "   OK"

# ── Step 7: 安装 Python 依赖 ──
echo "[7/8] 安装 Python 科学计算库..."
pip3 install --user -q numpy scipy matplotlib pyyaml pytest scikit-learn open3d 2>&1 | tail -1
echo "   OK"

# ── Step 8: 克隆并编译 usv_h7 ──
echo "[8/8] 克隆并编译 usv_h7..."
cd ~
if [ -d ~/usv_h7 ]; then
    echo "   仓库已存在，git pull..."
    cd ~/usv_h7 && git pull
else
    git clone https://github.com/ychengkingdom/usv_h7.git ~/usv_h7
    cd ~/usv_h7
fi

echo "   rosdep install..."
rosdep install --from-paths src --ignore-src -r -y 2>&1 | tail -3

echo "   colcon build..."
source /opt/ros/humble/setup.bash
colcon build --symlink-install 2>&1 | tail -5
echo "   OK"

# ── 完成 ──
echo ""
echo "=== 安装完成! ==="
echo ""
echo "将以下行加入 ~/.bashrc (如果尚未添加):"
echo '  source /opt/ros/humble/setup.bash'
echo '  source ~/usv_h7/install/setup.bash'
echo ""
echo "运行测试:"
echo "  cd ~/usv_h7 && source install/setup.bash"
echo "  colcon test --packages-select usv_perception usv_control usv_planning"
