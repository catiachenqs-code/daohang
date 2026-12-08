#!/usr/bin/env bash
# #14 第 2 项：离线排站预检（四场景 + 墙距 + 栅格旋转包络四档对照）
set -uo pipefail
cd /mnt/d/导航 || exit 1
python3 scripts/p12_station_precheck.py \
  > /mnt/d/导航/AIMemory/p14_station_precheck.log 2>&1
echo "rc=$?"
tail -n 200 /mnt/d/导航/AIMemory/p14_station_precheck.log
