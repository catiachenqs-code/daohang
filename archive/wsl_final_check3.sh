#!/bin/bash
echo "=== 所有 pile 实体（名字+坐标） ==="
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -E 'name: "pile' -A5 | grep -E 'name: "pile|x:|y:'
echo ""
echo "=== _0 复制品计数 ==="
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -cE '_0"'
