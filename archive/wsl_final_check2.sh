#!/bin/bash
ign service -s /world/laboratory/scene/info --reqtype ignition.msgs.Empty --reptype ignition.msgs.Scene \
  --timeout 5000 --req '' 2>&1 | grep -E 'name: "(pile|rebar|ranger_mini)' -A5 | grep -E 'name:|x:|y:' | head -20
