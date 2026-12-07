#!/bin/bash
# 打印当前已安装 ranger_mini_v3_navigation 的代码指纹，算法与评测写进 summary 的完全一致。
# 用途：四臂批次开跑前的预检。与最近一轮 summary 里的 sha256_12 相同 = 评测代码没变，
# 不同 = 先查明原因，别直接开跑（见 执行安排文档 §E1）。
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash
python3 - <<'PY'
from ranger_mini_v3_navigation.fingerprint import code_version
v = code_version()
for k in ("sha256_12", "n_files", "root", "git", "git_dirty"):
    print("%-10s %s" % (k, v.get(k)))
PY
