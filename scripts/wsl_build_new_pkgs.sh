#!/bin/bash
# 构建新增包（接口包 + L2/L3/L4/L5/SLAM/仿真扩展），同步 D 盘主本 → 目标工作区 → 纯拷贝重建。
# 用法：bash wsl_build_new_pkgs.sh [包名...]   不带参数 = 全部新增包
# 可用环境变量：WS（默认 ~/ranger_ws）、COLCON_WORKERS（默认 2）
set +u
D=/mnt/d/导航
WS="${WS:-$HOME/ranger_ws}"
ALL="ranger_mini_v3_interfaces ranger_mini_v3_targetperception ranger_mini_v3_stationplan ranger_mini_v3_docking ranger_mini_v3_mission ranger_mini_v3_slam ranger_mini_v3_sim_ext"
PKGS="${*:-$ALL}"
source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
mkdir -p "$WS/src"
BUILD=""
for p in $PKGS; do
  [ -d "$D/$p" ] || { echo "[跳过] $p 目录不存在"; continue; }
  rm -rf "$WS/src/$p" "$WS/build/$p" "$WS/install/$p"
  mkdir -p "$WS/src/$p"
  # 不拷 __pycache__/.pytest_cache
  (cd "$D/$p" && tar cf - --exclude=__pycache__ --exclude=.pytest_cache .) | (cd "$WS/src/$p" && tar xf -)
  BUILD="$BUILD $p"
done
[ -z "$BUILD" ] && { echo "没有可构建的包"; exit 1; }
cd "$WS"
WORKERS="${COLCON_WORKERS:-2}"
colcon build --parallel-workers "$WORKERS" --packages-select $BUILD > /tmp/build_new.log 2>&1
rc=$?
echo "build_rc=$rc"
grep -E "Finished|Failed|ERROR|error:" /tmp/build_new.log | head -30
exit $rc
