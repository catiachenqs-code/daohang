#!/usr/bin/env bash
# #11 第一段：near_window 扫描（先验邻域半宽对先验扰动鲁棒性的影响）
cd /mnt/d/导航 || exit 1
source /opt/ros/humble/setup.bash
for w in 0.75 1.00 1.20; do
  echo "### near_window=${w}"
  python3 scripts/flat_a_datadriven_p11.py --yaw-margin 1.15 --near-window "${w}" 2>&1 | tail -7
done
echo "### 全帧参与（关闭低速门控，near_window=0.75）"
python3 scripts/flat_a_datadriven_p11.py --yaw-margin 1.15 --all-frames 2>&1 | tail -7
echo "### yaw_margin=1.00（缺省）"
python3 scripts/flat_a_datadriven_p11.py --yaw-margin 1.00 2>&1 | tail -7
