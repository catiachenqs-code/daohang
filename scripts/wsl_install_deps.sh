#!/bin/bash
# 安装 2027 项目新增的 ROS 2 Humble 依赖（幂等，可在本机 WSL 与实验室服务器重复执行）。
# 用法：printf '%s\n' "<sudo密码>" | bash wsl_install_deps.sh
# 密码仅从标准输入读取，不写入任何文件。
# 注意：不能开 set -u，ROS 的 setup.bash 会引用未定义变量。
read -rs PW
PKGS="ros-humble-opennav-docking ros-humble-apriltag-ros ros-humble-robot-localization ros-humble-pcl-ros ros-humble-image-proc ros-humble-depth-image-proc ros-humble-pointcloud-to-laserscan"
# 镜像上的旧 .deb 会被替换，索引过期时安装会 404，所以先更新索引
echo "$PW" | sudo -S -p '' apt-get update 2>&1 | tail -5
echo "$PW" | sudo -S -p '' apt-get install -y --no-install-recommends $PKGS 2>&1 | tail -15
echo "== 安装结果核对 =="
source /opt/ros/humble/setup.bash
for p in opennav_docking apriltag_ros robot_localization pcl_ros image_proc depth_image_proc pointcloud_to_laserscan; do
  if ros2 pkg prefix $p >/dev/null 2>&1; then echo "  [有] $p"; else echo "  [无] $p"; fi
done
