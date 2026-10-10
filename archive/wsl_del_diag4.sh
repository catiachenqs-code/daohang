#!/bin/bash
# 找出 remove 真正能删掉的调用方式
echo "=== A) name + type: MODEL ==="
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'name: "pile_extra_1" type: MODEL' 2>&1 | head -2
sleep 1
echo "--- 删后场景检查 ---"
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -cE 'name: "pile_extra_1"' | xargs echo 'pile_extra_1 出现次数:'

echo ""
echo "=== B) 按 id 删（先取 id） ==="
ID=$(ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -B1 -A1 'name: "pile_extra_1"' | grep -oE 'id: [0-9]+' | head -1 | grep -oE '[0-9]+')
echo "目标 id=$ID"
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean \
  --timeout 3000 --req "id: $ID" 2>&1 | head -2
sleep 1
echo "--- 删后场景检查 ---"
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -cE 'name: "pile_extra_1"' | xargs echo 'pile_extra_1 出现次数:'
