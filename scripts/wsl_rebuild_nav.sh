#!/bin/bash
# 重建两个自研包 = 同步 D 盘主本 → 删旧产物 → 纯拷贝重建 → 内容级验证
# ⚠️ 改任何 .py/.yaml/.launch 后必须跑这个：
#    load 路径是 install/ 的拷贝（增量构建还会留 build/ 陈旧副本），主本改动不会自动生效
D=/mnt/d/导航
SRC_NAV=~/ranger_ws/src/ranger_mini_v3_navigation
SRC_NAV2=~/ranger_ws/src/ranger_mini_v3_nav2

source /opt/ros/humble/setup.bash
cd ~/ranger_ws

echo "=== 1) 同步 D 盘主本 → WSL src ==="
cp "$D/ranger_mini_v3_navigation/ranger_mini_v3_navigation/"*.py "$SRC_NAV/ranger_mini_v3_navigation/"
cp "$D/ranger_mini_v3_navigation/setup.py" "$D/ranger_mini_v3_navigation/setup.cfg" "$D/ranger_mini_v3_navigation/package.xml" "$SRC_NAV/"   # 入口点/依赖变了必须同步清单
cp "$D/ranger_mini_v3_navigation/scenarios/"*.yaml "$SRC_NAV/scenarios/" 2>/dev/null
cp "$D/ranger_mini_v3_navigation/tasks/"*.yaml "$SRC_NAV/tasks/" 2>/dev/null
cp "$D/ranger_mini_v3_navigation/launch/"*.py "$SRC_NAV/launch/" 2>/dev/null
cp "$D/ranger_mini_v3_nav2/config/"*.yaml "$SRC_NAV2/config/"
cp "$D/ranger_mini_v3_nav2/launch/"*.py "$SRC_NAV2/launch/"

echo "=== 2) 删旧产物（防增量构建留陈旧副本/陈旧 pyc） ==="
rm -rf build/ranger_mini_v3_navigation install/ranger_mini_v3_navigation
rm -rf build/ranger_mini_v3_nav2 install/ranger_mini_v3_nav2
find "$SRC_NAV" "$SRC_NAV2" -name "__pycache__" -type d -exec rm -rf {} + 2>/dev/null

echo "=== 3) 纯拷贝重建 ==="
colcon build --packages-select ranger_mini_v3_navigation ranger_mini_v3_nav2 \
    > /tmp/build.log 2>&1
echo "build_rc=$?"
tail -2 /tmp/build.log

echo "=== 4) 内容级验证 ==="
source ~/ranger_ws/install/setup.bash
python3 - <<'EOF'
import ranger_mini_v3_navigation.eval_runner as m
import ranger_mini_v3_navigation.cmd_vel_speed_limiter as lim
import ranger_mini_v3_navigation.perception_error_injector as inj
from ranger_mini_v3_navigation.fingerprint import code_version
ok1 = hasattr(m.EvalRunner, '_send_goal')
ok2 = hasattr(m.EvalRunner, '_spin_until_wall')
print("EvalRunner.has _send_goal:", ok1)
print("EvalRunner.has _spin_until_wall:", ok2)
print("limiter:", hasattr(lim, 'CmdVelSpeedLimiter'),
      "injector:", hasattr(inj, 'PerceptionErrorInjector'))
print("fingerprint:", code_version()["sha256_12"], code_version()["git"])
zr = None
for line in open('/home/<user>/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/nav2_params.yaml'):
    if 'z_rand' in line:
        zr = line.strip()
print("installed z_rand:", zr)
assert ok1 and ok2, "eval_runner 仍是旧代码！"
assert zr and '0.05' in zr, "nav2 参数未同步！"
print("新代码+新参数确认加载")
EOF
echo REBUILD_DONE
