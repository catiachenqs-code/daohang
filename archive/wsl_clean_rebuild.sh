#!/bin/bash
# 干净重建：删 build/install 后纯拷贝安装（绕开 egg-link/增量缓存的一切怪象）
D=/mnt/d/导航/ranger_mini_v3_navigation
SRC_WSL=~/ranger_ws/src/ranger_mini_v3_navigation

source /opt/ros/humble/setup.bash
cd ~/ranger_ws

echo "=== 1) 同步主本 → src ==="
cp "$D/ranger_mini_v3_navigation/"*.py "$SRC_WSL/ranger_mini_v3_navigation/"

echo "=== 2) 删旧产物 ==="
rm -rf build/ranger_mini_v3_navigation install/ranger_mini_v3_navigation

echo "=== 3) 纯拷贝重建 ==="
colcon build --packages-select ranger_mini_v3_navigation > /tmp/build.log 2>&1
echo "build_rc=$?"
tail -2 /tmp/build.log

echo "=== 4) 内容级验证 ==="
source ~/ranger_ws/install/setup.bash
python3 - <<'EOF'
import inspect
import ranger_mini_v3_navigation.eval_runner as m
print("load path:", inspect.getsourcefile(m))
print("has _send_goal:", hasattr(m, '_send_goal'))
print("has _spin_until_wall:", hasattr(m, '_spin_until_wall'))
assert hasattr(m, '_send_goal'), "仍是旧代码！"
print("新代码确认加载")
EOF
echo CLEAN_REBUILD_DONE
