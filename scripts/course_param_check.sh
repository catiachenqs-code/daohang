#!/bin/bash
# 本机事实核对（2026-11-13）：07P/08P 引用的 AMCL 参数与路径
P=~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/config/nav2_params.yaml
echo "== amcl 段关键参数 =="
grep -E "set_initial_pose|initial_pose\.|z_hit|z_rand|z_max|max_beams|max_particles|min_particles|alpha1|robot_model_type|scan_topic|tf_broadcast" "$P" | head -16
echo "== src 路径 =="
ls ~/ranger_ws/src/ranger_mini_v3_nav2/config/nav2_params.yaml 2>/dev/null || echo "src 下无（以 install 路径为准）"
echo "== maps =="
ls ~/ranger_ws/install/ranger_mini_v3_nav2/share/ranger_mini_v3_nav2/maps/ 2>/dev/null
echo "== use_sim_time 顶层 =="
grep -c "use_sim_time" "$P"
