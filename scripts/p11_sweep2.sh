#!/usr/bin/env bash
# #11 第一段：先验鲁棒包络扫描（near_window / c_range / roi_extra）
cd /mnt/d/导航 || exit 1
source /opt/ros/humble/setup.bash
echo "### 缺省（near=0.75 c=0.60 roi+0）"
python3 scripts/flat_a_datadriven_p11.py --yaw-margin 1.15 2>&1 | tail -6
echo "### 放宽（near=1.20 c=0.90 roi+0.36）"
python3 scripts/flat_a_datadriven_p11.py --yaw-margin 1.15 \
  --near-window 1.20 --c-range 0.90 --roi-extra 0.36 2>&1 | tail -6
