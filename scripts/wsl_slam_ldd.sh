#!/bin/bash
# 列出每个 slam_toolbox 可执行文件链接的 slam_toolbox 系共享库，用来确认某个模式的代码有没有被链进来。
source /opt/ros/humble/setup.bash
cd /opt/ros/humble/lib/slam_toolbox || exit 1
for f in *_node; do
  printf '%-40s -> ' "$f"
  ldd "$f" | grep -oE 'lib[a-zA-Z_]*(slam_toolbox|toolbox_common|karto)[a-zA-Z_]*\.so' | sort -u | tr '\n' ' '
  echo
done
echo
echo "--- lifelong 可执行文件是否随包安装（应为空 = 未安装）"
ls /opt/ros/humble/lib/slam_toolbox | grep -i lifelong || echo "(无)"
