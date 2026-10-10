#!/bin/bash
echo "=== 场上 pile/rebar 实体 ==="
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -A6 'name: "pile_extra_1"' | head -10
