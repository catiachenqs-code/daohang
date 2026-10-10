#!/bin/bash
# 诊断 delete_entity 的正确调用格式 + 查当前场景实体
source /opt/ros/humble/setup.bash 2>/dev/null

echo "=== 1) scene/info 原始输出（前25行） ==="
ign service -s /world/laboratory/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene \
  --timeout 5000 --req "" 2>&1 | head -25

echo ""
echo "=== 2) 可用服务列表（delete相关） ==="
ign service --list 2>/dev/null | grep -iE "delete|scene" | head -5

echo ""
echo "=== 3) delete 试法A: 纯 name ==="
ign service -s /world/laboratory/delete_entity --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'name: "pile_extra_1"' 2>&1 | head -3

echo ""
echo "=== 4) delete 试法B: name + type: MODEL ==="
ign service -s /world/laboratory/delete_entity --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'name: "pile_extra_1" type: MODEL' 2>&1 | head -3
