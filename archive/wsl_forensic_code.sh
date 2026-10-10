#!/bin/bash
# 取证：ros2 run 环境下实际加载的 eval_runner 是新是旧 + pycache 时间戳
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
echo "=== 1) 内容级：加载的模块有没有 _send_goal（新代码特征） ==="
python3 - <<'EOF'
import ranger_mini_v3_navigation.eval_runner as m
print("has _send_goal:", hasattr(m, '_send_goal'))
print("has _spin_until_wall:", hasattr(m, '_spin_until_wall'))
import inspect
src_file = inspect.getsourcefile(m)
print("src file:", src_file)
# 已加载进内存的 _run_task 里有没有 goal_reject 之外的新路径
src = inspect.getsource(m.EvalRunner._run_task)
print("run_task contains _send_goal:", "_send_goal" in src)
EOF
echo "=== 2) pycache 时间戳（WSL 视角） ==="
PKG=/mnt/d/导航/ranger_mini_v3_navigation/ranger_mini_v3_navigation
ls -la --time-style=full-iso $PKG/eval_runner.py $PKG/__pycache__/ 2>/dev/null | head -8
echo "=== 3) WSL src 侧还有没有独立副本 ==="
ls -la ~/ranger_ws/src/ | grep -i ranger | head -4
readlink -f ~/ranger_ws/src/ranger_mini_v3_navigation 2>/dev/null
echo FORENSIC_DONE
