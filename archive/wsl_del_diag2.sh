#!/bin/bash
# 假设检验：Fortress 下用 ignition.msgs.* 而不是 gz.msgs.*
echo "=== 1) scene/info 用 ignition.msgs.Empty ==="
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | head -20

echo ""
echo "=== 2) 完整服务列表里的 delete ==="
ign service --list 2>/dev/null | grep -i delete

echo ""
echo "=== 3) delete 用 ignition.msgs.Entity + 纯name ==="
ign service -s /world/laboratory/delete_entity --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'name: "pile_extra_1"' 2>&1 | head -3
