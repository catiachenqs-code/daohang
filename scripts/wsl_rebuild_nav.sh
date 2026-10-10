#!/bin/bash
# 重建 ranger_mini_v3_navigation = 同步 D 盘主本 → 删旧产物 → 纯拷贝重建 → 内容级验证
# ⚠️ 改任何 .py 后必须跑这个：
#    load 路径是 install/ 的拷贝（增量构建还会留 build/ 陈旧副本），主本改动不会自动生效
D=/mnt/d/导航/ranger_mini_v3_navigation
SRC_WSL=~/ranger_ws/src/ranger_mini_v3_navigation

source /opt/ros/humble/setup.bash
cd ~/ranger_ws

echo "=== 1) 同步 D 盘主本 → WSL src ==="
cp "$D/ranger_mini_v3_navigation/"*.py "$SRC_WSL/ranger_mini_v3_navigation/"

echo "=== 2) 删旧产物（防增量构建留陈旧副本/陈旧 pyc） ==="
rm -rf build/ranger_mini_v3_navigation install/ranger_mini_v3_navigation
find "$SRC_WSL" -name "__pycache__" -type d -exec rm -rf {} + 2>/dev/null

echo "=== 3) 纯拷贝重建 ==="
colcon build --packages-select ranger_mini_v3_navigation > /tmp/build.log 2>&1
echo "build_rc=$?"
tail -2 /tmp/build.log

echo "=== 4) 内容级验证（注意 _send_goal 是类方法，要查 EvalRunner） ==="
source ~/ranger_ws/install/setup.bash
python3 - <<'EOF'
import ranger_mini_v3_navigation.eval_runner as m
ok1 = hasattr(m.EvalRunner, '_send_goal')
ok2 = hasattr(m.EvalRunner, '_spin_until_wall')
print("EvalRunner.has _send_goal:", ok1)
print("EvalRunner.has _spin_until_wall:", ok2)
assert ok1 and ok2, "仍是旧代码！"
print("新代码确认加载")
EOF
echo REBUILD_DONE
