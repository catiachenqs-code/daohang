#!/bin/bash
# WSL Ubuntu-22.04: apt 换清华源 + ROS 2 Humble 全套安装
set -e
export DEBIAN_FRONTEND=noninteractive

echo "== [1/4] apt 换清华源 =="
cp /etc/apt/sources.list /etc/apt/sources.list.bak 2>/dev/null || true
cat >/etc/apt/sources.list <<'EOF'
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-updates main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-backports main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-security main restricted universe multiverse
EOF
apt-get update -y

echo "== [2/4] ROS 2 清华镜像源 =="
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" >/etc/apt/sources.list.d/ros2.list
apt-get update -y

echo "== [3/4] 安装 ROS 2 Humble + 仿真/导航依赖（大块下载，慢慢等） =="
apt-get install -y \
  ros-humble-desktop \
  ros-dev-tools \
  ignition-fortress \
  ros-humble-ros-gz-bridge \
  ros-humble-controller-manager \
  ros-humble-ros2-controllers \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions \
  python3-vcstool \
  python3-numpy \
  libgflags-dev \
  git

echo "== [4/4] 用户环境配置 =="
SU=/home/<user>/.bashrc
grep -q "/opt/ros/humble/setup.bash" $SU || echo "source /opt/ros/humble/setup.bash" >> $SU
echo "ROS_HUMBLE_INSTALL_DONE ($(date))"
