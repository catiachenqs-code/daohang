#!/usr/bin/env bash
# Ranger Mini V3 理论/实操课的 Ubuntu/WSL 环境准备。
#
# ⚠️ 2026-11-13 起，默认【不要执行】本脚本。
#   本机环境已齐备：Ubuntu 22.04.5 + /opt/ros/humble + ~/ranger_ws + 两个自研包 + 上游仿真包。
#   本脚本会 cp -a 覆盖 ~/ranger_ws/src 并 colcon build 重建 install/；
#   项目 30+ 个 wsl_*.sh 与夜批批次正在读取 install/ 里的 nav2_params.yaml / maps/lab.yaml 快照，
#   执行会改掉正在被读取的文件、抹掉实验期间的现场版本。实验批次运行期间严禁执行。
#   教学请走 C:/Users/<user>\Desktop\ros2\01P_实操_环境与小车动起来.md 的「复用现有环境 + 只读验收」。
#   仅当明确要重建工作区、且确认没有任何实验在跑时，才由人手动决定执行。
#
# 用法（仅在确认上述前提后）：bash /mnt/d/导航/scripts/wsl_setup_learning_env.sh
# 边界：只准备开发/仿真环境，不连接或驱动真实车辆，不删出厂工作区。
# 注意：不用 set -u，ROS 的 setup.bash 可能引用未定义变量。
set -o pipefail

REPO="${1:-/mnt/d/导航}"
WS="$HOME/ranger_ws"
ENV_FILE="$HOME/ranger_env.sh"
LOG_PREFIX="[ranger-setup]"

fail() {
    echo "$LOG_PREFIX 失败：$1" >&2
    exit 1
}

echo "$LOG_PREFIX === 1/8 系统与仓库检查 ==="
[ -r /etc/os-release ] || fail "无法识别 Linux 系统"
. /etc/os-release
[ "${ID:-}" = "ubuntu" ] || fail "需要 Ubuntu，当前为 ${ID:-unknown}"
[ "${VERSION_ID:-}" = "22.04" ] || fail "需要 Ubuntu 22.04，当前为 ${VERSION_ID:-unknown}"
[ -d "$REPO/ranger_mini_v3_nav2" ] || fail "找不到 $REPO/ranger_mini_v3_nav2"
[ -d "$REPO/ranger_mini_v3_navigation" ] || fail "找不到 $REPO/ranger_mini_v3_navigation"
SIM_REPO="$REPO/仿真(1)/ranger_laboratory_navigation_ws_20260923"
[ -d "$SIM_REPO/src/ranger_mini_v3_gazebo" ] || fail "找不到上游仿真包：$SIM_REPO"
echo "$LOG_PREFIX Ubuntu 22.04；仓库=$REPO；工作区=$WS"

echo "$LOG_PREFIX === 2/8 安装 ROS2 Humble 与构建依赖（需要 sudo）==="
if [ ! -f /opt/ros/humble/setup.bash ]; then
    sudo apt-get update || fail "apt update 失败"
    sudo apt-get install -y ca-certificates curl gnupg lsb-release || fail "安装密钥工具失败"
    sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg || fail "下载 ROS 密钥失败"
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null || fail "写入 ROS 软件源失败"
fi
sudo apt-get update || fail "apt update 失败"
sudo apt-get install -y \
    ros-humble-desktop ros-dev-tools \
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
    ros-humble-pointcloud-to-laserscan ros-humble-teleop-twist-keyboard \
    ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
    ros-humble-controller-manager ros-humble-ros2-controllers \
    ros-humble-tf2-tools ros-humble-rqt-graph \
    ignition-fortress python3-colcon-common-extensions python3-vcstool \
    python3-numpy python3-pytest python3-yaml libgflags-dev git can-utils \
    || fail "apt 依赖安装失败"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash || fail "无法加载 ROS2 Humble"

echo "$LOG_PREFIX === 3/8 准备源码工作区 ==="
mkdir -p "$WS/src" || fail "无法创建 $WS/src"
# 上游的三个仿真包：已存在则保留现场版本；不存在才从权威交接包复制。
for pkg in ranger_mini_v3_description ranger_mini_v3_gazebo rokae_description; do
    src="$SIM_REPO/src/$pkg"
    dst="$WS/src/$pkg"
    [ -d "$src" ] || fail "缺少仿真源包 $src"
    if [ -d "$dst" ]; then
        echo "$LOG_PREFIX 保留已有 $dst（不覆盖仿真现场修改）"
    else
        cp -r "$src" "$dst" || fail "复制 $pkg 失败"
        echo "$LOG_PREFIX 已复制 $pkg"
    fi
done
# 自研两包：以 D 盘主本为权威，覆盖同名文件；不删除目的目录中的其他文件。
for pkg in ranger_mini_v3_navigation ranger_mini_v3_nav2; do
    src="$REPO/$pkg"
    dst="$WS/src/$pkg"
    mkdir -p "$dst" || fail "无法创建 $dst"
    cp -a "$src/." "$dst/" || fail "同步 $pkg 失败"
    echo "$LOG_PREFIX 已同步权威主本 $pkg"
done
chmod +x "$WS/src/ranger_mini_v3_gazebo/scripts/"*.py 2>/dev/null || true
chmod +x "$WS/src/ranger_mini_v3_navigation/ranger_mini_v3_navigation/"*.py 2>/dev/null || true

echo "$LOG_PREFIX === 4/8 ARM64 的 Gazebo ROS 控制依赖（x86_64 自动跳过）==="
if [ "$(uname -m)" = "aarch64" ] && [ ! -f "$HOME/gazebo_ros2_control_ws/install/setup.bash" ]; then
    GZ_WS="$HOME/gazebo_ros2_control_ws"
    mkdir -p "$GZ_WS/src" || fail "无法创建 $GZ_WS"
    vcs import "$GZ_WS/src" < "$SIM_REPO/dependencies.repos" || fail "导入 Gazebo 控制依赖失败"
    cd "$GZ_WS" || fail "无法进入 $GZ_WS"
    colcon build --symlink-install --executor parallel --parallel-workers 2 \
        --packages-select ros_gz_sim gz_ros2_control ign_ros2_control \
        || fail "ARM64 Gazebo 控制依赖构建失败"
fi

echo "$LOG_PREFIX === 5/8 构建 Ranger 工作区 ==="
if [ -f "$HOME/gazebo_ros2_control_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/gazebo_ros2_control_ws/install/setup.bash" || fail "加载 Gazebo 控制依赖失败"
fi
cd "$WS" || fail "无法进入 $WS"
colcon build --symlink-install || fail "colcon build 失败；请保留上方首个错误"
# shellcheck disable=SC1091
source "$WS/install/setup.bash" || fail "构建后无法加载工作区"

echo "$LOG_PREFIX === 6/8 运行包测试 ==="
cd "$WS/src/ranger_mini_v3_navigation" || fail "无法进入测试目录"
python3 -m pytest test -q || fail "Python 单测未全部通过"
cd "$WS" || fail "无法回到工作区"
colcon test --packages-select ranger_mini_v3_navigation ranger_mini_v3_nav2 \
    || fail "colcon test 执行失败"
colcon test-result --verbose || fail "colcon 测试存在失败项"

echo "$LOG_PREFIX === 7/8 安装环境入口并做 launch 静态验收 ==="
cat > "$ENV_FILE" <<'EOF'
# Ranger Mini V3 ROS2 学习环境；由 wsl_setup_learning_env.sh 生成。
source /opt/ros/humble/setup.bash
if [ -f "$HOME/gazebo_ros2_control_ws/install/setup.bash" ]; then
    source "$HOME/gazebo_ros2_control_ws/install/setup.bash"
fi
if [ -f "$HOME/ranger_ws/install/setup.bash" ]; then
    source "$HOME/ranger_ws/install/setup.bash"
fi
EOF
if ! grep -Fq 'source "$HOME/ranger_env.sh"' "$HOME/.bashrc" 2>/dev/null; then
    printf '\n# Ranger Mini V3 ROS2 学习环境\nsource "$HOME/ranger_env.sh"\n' >> "$HOME/.bashrc" \
        || fail "无法写入 ~/.bashrc"
fi
source "$ENV_FILE" || fail "无法加载 $ENV_FILE"
ros2 pkg prefix ranger_mini_v3_nav2 || fail "找不到 ranger_mini_v3_nav2"
ros2 pkg prefix ranger_mini_v3_navigation || fail "找不到 ranger_mini_v3_navigation"
ros2 pkg prefix ranger_mini_v3_gazebo || fail "找不到 ranger_mini_v3_gazebo"
ros2 launch ranger_mini_v3_nav2 slam.launch.py --show-args >/tmp/ranger_slam_args.txt \
    || fail "slam.launch.py 静态验收失败"
ros2 launch ranger_mini_v3_nav2 navigation.launch.py --show-args >/tmp/ranger_navigation_args.txt \
    || fail "navigation.launch.py 静态验收失败"
ros2 launch ranger_mini_v3_nav2 real_robot.launch.py --show-args >/tmp/ranger_real_args.txt \
    || fail "real_robot.launch.py 静态验收失败"

echo "$LOG_PREFIX === 8/8 完成 ==="
echo "$LOG_PREFIX ROS_DISTRO=$ROS_DISTRO"
echo "$LOG_PREFIX 新终端会自动加载；当前终端可执行：source ~/ranger_env.sh"
echo "$LOG_PREFIX 下一步：ros2 launch ranger_mini_v3_gazebo laboratory_sim.launch.py start_gazebo_gui:=true start_sensor_rviz:=false enable_cameras:=false"
echo "$LOG_PREFIX 本脚本没有连接或驱动真实车辆；实车操作必须按课程安全清单执行。"
