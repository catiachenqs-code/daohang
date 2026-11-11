#!/usr/bin/env bash
# 阶段 A 一键脚本（2026-10-28 实车 bring-up 计划）：原生 Ubuntu 22.04 上
#   装 ROS 2 Humble → 建 ~/ranger_ws → 拷入两个包 → colcon build → 跑单测。
# 用法（Ubuntu 侧）:
#   bash ubuntu_stageA_setup.sh [仓库根目录]
#   缺省在 /media/*/* 与 /mnt/* 下自动找 Windows 分区里的 导航/ 目录。
# 注意：本脚本不动 WSL、不动机器人；装 ROS 部分需要 sudo 密码。
# 退出码：0 全部通过；1 环境不符；2 仓库没找到；3 编译或单测失败。
# 守则：不用 set -u（ROS setup.bash 依赖未定义变量）。
set -o pipefail

LOG_PREFIX="[stageA]"
FAIL=0

echo "$LOG_PREFIX === 阶段 A：环境自检 ==="

# --- 1. 系统检查：Ubuntu 22.04、非 WSL ---
if ! grep -q 'Ubuntu 22.04' /etc/os-release 2>/dev/null; then
    echo "$LOG_PREFIX ✗ 不是 Ubuntu 22.04（jammy）。本脚本只支持 22.04 + Humble。" >&2
    exit 1
fi
if grep -qi microsoft /proc/version 2>/dev/null; then
    echo "$LOG_PREFIX ✗ 这是 WSL。阶段 A 要在原生 Ubuntu 分区跑（重启选择 Ubuntu）。" >&2
    exit 1
fi
echo "$LOG_PREFIX ✓ Ubuntu 22.04 原生环境"

# --- 2. 找仓库（参数 > Windows 分区挂载点 > 家目录） ---
REPO_DIR="${1:-}"
if [ -z "$REPO_DIR" ]; then
    for d in /media/*/* /mnt/* "$HOME"; do
        [ -d "$d/导航/ranger_mini_v3_navigation" ] && REPO_DIR="$d/导航" && break
    done
fi
if [ -z "$REPO_DIR" ] || [ ! -d "$REPO_DIR/ranger_mini_v3_navigation" ]; then
    echo "$LOG_PREFIX ✗ 没找到仓库（需含 ranger_mini_v3_navigation/ 的'导航'目录）。" >&2
    echo "$LOG_PREFIX   手动指定：bash ubuntu_stageA_setup.sh /path/to/导航" >&2
    exit 2
fi
echo "$LOG_PREFIX ✓ 仓库：$REPO_DIR"

# --- 3. 装 ROS 2 Humble（已装则跳过） ---
if [ -f /opt/ros/humble/setup.bash ]; then
    echo "$LOG_PREFIX ✓ ROS 2 Humble 已安装"
else
    echo "$LOG_PREFIX === 安装 ROS 2 Humble desktop（需 sudo）==="
    sudo apt-get update -y || { echo "$LOG_PREFIX ✗ apt update 失败（先确认能上网）" >&2; exit 1; }
    sudo apt-get install -y curl gnupg lsb-release
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -y
    sudo apt-get install -y ros-humble-desktop ros-dev-tools \
        ros-humble-navigation2 ros-humble-nav2-bringup \
        ros-humble-pointcloud-to-laserscan \
        || { echo "$LOG_PREFIX ✗ ROS 安装失败" >&2; exit 1; }
    echo "$LOG_PREFIX ✓ ROS 2 Humble 安装完成"
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# --- 4. 工作空间：拷两个包（原生 ext4 上用拷贝，不挂 NTFS 路径编译） ---
WS="$HOME/ranger_ws"
mkdir -p "$WS/src"
for pkg_name in ranger_mini_v3_navigation ranger_mini_v3_nav2; do
    src="$REPO_DIR/$pkg_name"
    dst="$WS/src/$pkg_name"
    if [ -d "$src" ]; then
        rm -rf "$dst"
        cp -r "$src" "$dst"
        find "$dst" -name __pycache__ -type d -exec rm -rf {} + 2>/dev/null
        rm -rf "$dst/build" "$dst/install" "$dst/log"
        echo "$LOG_PREFIX ✓ 拷入 $pkg_name"
    else
        echo "$LOG_PREFIX ✗ 缺 $src" >&2
        FAIL=1
    fi
done
[ "$FAIL" -ne 0 ] && exit 2

# --- 5. 编译 ---
echo "$LOG_PREFIX === colcon build ==="
cd "$WS" || exit 3
if ! colcon build --symlink-install; then
    echo "$LOG_PREFIX ✗ 编译失败" >&2
    exit 3
fi
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
echo "$LOG_PREFIX ✓ 编译通过"

# --- 6. 单测（阶段 A 退出标准：全绿，证明包对 gazebo 无硬依赖） ---
echo "$LOG_PREFIX === pytest ==="
cd "$WS/src/ranger_mini_v3_navigation" || exit 3
if python3 -m pytest test -q; then
    echo "$LOG_PREFIX ✓ 单测全绿 —— 阶段 A 退出标准达成"
else
    echo "$LOG_PREFIX ✗ 有单测失败（记录失败名单，不要带病进阶段 B）" >&2
    exit 3
fi

echo "$LOG_PREFIX === 阶段 A 完成。下一步（阶段 B，现场）：==="
echo "$LOG_PREFIX  1. 连 <robot-host> → ssh <user>@<robot-ip>"
echo "$LOG_PREFIX  2. tar 备份出厂 ~/agilex_ws（改动前必做）"
echo "$LOG_PREFIX  3. 底盘 CAN + 雷达 bring-up，详见 D:\\导航\\实车bring-up计划_2026-10-28.md"
