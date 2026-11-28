#!/bin/bash
# 全量单测（基线 77 passed）。用法: wsl -d Ubuntu-22.04 -- bash /mnt/d/导航/scripts/wsl_unit_tests.sh
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
cd /mnt/d/导航 || exit 1
python3 -m pytest ranger_mini_v3_navigation/test -q 2>&1 | tail -3