#!/usr/bin/env bash
set +u
export DISPLAY="${DISPLAY:-:0}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOCALHOST_ONLY=1

rm -rf /dev/shm/fastrtps*
source /opt/ros/humble/setup.bash
source ~/ranger_ws/install/setup.bash

GZ_SHARE=$(ros2 pkg prefix ranger_mini_v3_gazebo)/share/ranger_mini_v3_gazebo
SIM_EXT_SHARE=$(ros2 pkg prefix ranger_mini_v3_sim_ext)/share/ranger_mini_v3_sim_ext
DESC_SHARE=$(ros2 pkg prefix ranger_mini_v3_description)/share
ROKAE_SHARE=$(ros2 pkg prefix rokae_description)/share

export GZ_SIM_RESOURCE_PATH="$DESC_SHARE:$ROKAE_SHARE:$GZ_SHARE:$GZ_SHARE/worlds:$GZ_SHARE/models:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:${IGN_GAZEBO_RESOURCE_PATH:-}"

exec ign gazebo -r "$SIM_EXT_SHARE/worlds/laboratory_rebar_table.sdf" >/tmp/gazebo_gui.log 2>&1
