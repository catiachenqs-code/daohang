#!/bin/bash
echo "=== 1) 用 /remove 服务删 pile_extra_1 ==="
ign service -s /world/laboratory/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'name: "pile_extra_1"' 2>&1 | head -3

echo ""
echo "=== 2) 场上所有模型 ==="
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -E '^\s*name:' | head -20
