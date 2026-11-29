#!/bin/bash
# 毒轮体检（2026-11-13）：limiter 崩了的话，今天完成的轮次是否 SR=0 中毒
# 2026-11-29：日期改为动态当天（原写死 11-13，跨天即假阴性）
D=/mnt/d/导航/experiments/four_arm
TODAY=$(date +%F)
echo "== 今天完成轮次的 SR（按 mtime $TODAY） =="
for f in "$D"/*/run_*/*.summary.yaml; do
    [ -f "$f" ] || continue
    mt=$(stat -c %y "$f" | cut -c1-10)
    [ "$mt" = "$TODAY" ] || continue
    sr=$(grep -m1 "success_rate" "$f" | awk '{print $2}')
    echo "$f  SR=$sr"
done
echo "== navigation.launch 里 speed_limiter 默认 =="
grep -n "speed_limiter" ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/launch/navigation.launch.py | head -5
echo "== limiter 源码的 use_sim_time 声明 =="
grep -n "use_sim_time" ~/ranger_ws/install/ranger_mini_v3_navigation/lib/python3.10/site-packages/ranger_mini_v3_navigation/cmd_vel_speed_limiter.py | head -5
echo "== cmd_vel_to_joints 订阅哪个主题 =="
grep -rn "cmd_vel_scaled\|'/cmd_vel'" ~/ranger_ws/install/ranger_mini_v3_gazebo/lib/ranger_mini_v3_gazebo/cmd_vel_to_joints.py 2>/dev/null | head -4
