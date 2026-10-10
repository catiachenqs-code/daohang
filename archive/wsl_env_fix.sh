#!/bin/bash
# 把 WSL 仿真必需的环境修复写进 <user> 的 .bashrc（幂等）
SU=/home/<user>/.bashrc
MARK="# --- ranger sim env (WSL) ---"

if ! grep -qF "$MARK" $SU; then
cat >> $SU <<'EOF'

# --- ranger sim env (WSL) ---
# 1) 让 Gazebo Fortress 找到 ign_ros2_control 插件（/ros/humble/lib）
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
# 2) WSLg 的 d3d12 直通会让 OGRE2 纹理拷贝崩溃，强制 llvmpipe 软件渲染
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
# 3) 工作区
source /home/<user>/ranger_ws/install/setup.bash
EOF
echo "BASHRC_UPDATED"
else
echo "BASHRC_ALREADY_SET"
fi
tail -12 $SU
