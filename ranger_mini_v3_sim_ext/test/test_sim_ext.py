"""T5 单测：collision_monitor 配置规范、全向 4WS 逆运动学与角墩缩进 SDF 几何校验。"""
from __future__ import annotations

import ast
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_sim_ext.omni_kinematics import (  # noqa: E402
    WHEEL_RADIUS,
    compute_omni_4ws,
)

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
REPO_ROOT = os.path.abspath(os.path.join(PKG_ROOT, ".."))
CM_YAML = os.path.join(PKG_ROOT, "config", "collision_monitor_params.yaml")
OVERLAY_YAML = os.path.join(PKG_ROOT, "config", "nav2_3d_costmap_overlay.yaml")
NAV2_SAFE_LAUNCH = os.path.join(PKG_ROOT, "launch", "nav2_safe.launch.py")
DOCKING_L2_YAML = os.path.join(REPO_ROOT, "ranger_mini_v3_docking", "config", "docking_l2.yaml")
WORLD_SDF = os.path.join(PKG_ROOT, "worlds", "laboratory_recessed_supports.sdf")


def test_collision_monitor_params_schema_and_assumptions():
    yaml = pytest.importorskip("yaml")
    with open(CM_YAML, "r", encoding="utf-8") as handle:
        raw_text = handle.read()
        data = yaml.safe_load(raw_text)
    assert "假设值" in raw_text
    params = data["collision_monitor"]["ros__parameters"]
    assert params["base_frame_id"] == "base_link"
    assert params["odom_frame_id"] == "odom"
    assert set(params["polygons"]) == {"PolygonStop", "PolygonSlow"}
    assert params["PolygonStop"]["action_type"] == "stop"
    assert len(params["PolygonStop"]["points"]) == 8
    assert params["PolygonSlow"]["action_type"] == "slowdown"
    assert 0.0 < float(params["PolygonSlow"]["slowdown_ratio"]) < 1.0
    assert set(params["observation_sources"]) == {"scan", "depth_points"}
    assert params["depth_points"]["type"] == "pointcloud"
    assert params["depth_points"]["min_height"] < params["depth_points"]["max_height"]


def test_3d_costmap_overlay_has_height_filter():
    yaml = pytest.importorskip("yaml")
    with open(OVERLAY_YAML, "r", encoding="utf-8") as handle:
        raw_text = handle.read()
        data = yaml.safe_load(raw_text)
    assert "假设值" in raw_text
    lc = data["local_costmap"]["local_costmap"]["ros__parameters"]
    assert "obstacle_layer_3d" in lc["plugins"]
    dp = lc["obstacle_layer_3d"]["depth_points"]
    assert dp["data_type"] == "PointCloud2"
    assert -0.30 < dp["min_obstacle_height"] < dp["max_obstacle_height"]
    assert dp["max_obstacle_height"] > 0.52


def test_omni_4ws_kinematics_forward_lateral_spin_and_limits():
    steers, omegas = compute_omni_4ws(0.0, 0.0, 0.0)
    assert steers == (0.0, 0.0, 0.0, 0.0)
    assert omegas == (0.0, 0.0, 0.0, 0.0)

    # 纯直行
    steers_f, omegas_f = compute_omni_4ws(0.3, 0.0, 0.0)
    assert all(abs(s) < 1e-9 for s in steers_f)
    assert all(o == pytest.approx(0.3 / WHEEL_RADIUS) for o in omegas_f)

    # 纯横移 (+Y)
    steers_y, omegas_y = compute_omni_4ws(0.0, 0.2, 0.0)
    assert all(s == pytest.approx(0.5 * math.pi) for s in steers_y)
    assert all(o == pytest.approx(0.2 / WHEEL_RADIUS) for o in omegas_y)

    # 纯原地旋转 + 斜向运动：所有舵角必须落在 [-pi/2, +pi/2]
    for cmd in ((0.0, 0.0, 0.5), (0.2, 0.15, 0.3), (-0.2, -0.1, -0.4)):
        st, om = compute_omni_4ws(*cmd)
        assert all(-0.5 * math.pi - 1e-9 <= s <= 0.5 * math.pi + 1e-9 for s in st)
        assert any(abs(o) > 0.0 for o in om)


def test_recessed_supports_world_has_overhang():
    tree = ET.parse(WORLD_SDF)
    root = tree.getroot()
    supports = None
    for model in root.findall("./world/model"):
        if model.attrib.get("name") == "flat_rebar_supports":
            supports = model
            break
    assert supports is not None
    links = supports.findall("./link")
    assert len(links) == 4
    max_outer_extent = 0.0
    for link in links:
        pose_vals = [float(v) for v in link.find("./pose").text.split()]
        size_vals = [float(v) for v in link.find("./collision/geometry/box/size").text.split()]
        max_outer_extent = max(
            max_outer_extent,
            abs(pose_vals[0]) + 0.5 * size_vals[0],
            abs(pose_vals[1]) + 0.5 * size_vals[1],
        )
    # rebar_flat 半宽约 0.288 m，要求角墩外沿缩进留出至少 5 cm 悬挑
    assert max_outer_extent <= 0.23


def test_collision_monitor_max_points_comment_explains_threshold():
    with open(CM_YAML, "r", encoding="utf-8") as handle:
        raw_text = handle.read()
    lines = [ln for ln in raw_text.splitlines() if "max_points:" in ln]
    assert len(lines) == 2
    for ln in lines:
        assert "最小点数" in ln and "门限" in ln


def test_nav2_safe_launch_wires_collision_monitor_and_3d_overlay():
    yaml = pytest.importorskip("yaml")
    with open(NAV2_SAFE_LAUNCH, "r", encoding="utf-8") as handle:
        src = handle.read()
    tree = ast.parse(src)

    fn_names = {n.name for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    assert "generate_launch_description" in fn_names

    assert "nav2_3d_costmap_overlay.yaml" in src
    assert "collision_monitor_params.yaml" in src

    # 检查 AST 中是否存在速度链 remap 元组与 lifecycle_nodes
    tuples = set()
    lifecycle_list = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Tuple) and len(node.elts) == 2:
            if all(isinstance(e, ast.Constant) and isinstance(e.value, str) for e in node.elts):
                tuples.add((node.elts[0].value, node.elts[1].value))
        if isinstance(node, ast.Assign):
            for tgt in node.targets:
                if isinstance(tgt, ast.Name) and tgt.id == "lifecycle_nodes":
                    lifecycle_list = ast.literal_eval(node.value)

    assert ("cmd_vel_smoothed", "cmd_vel_raw") in tuples
    assert ("cmd_vel", "cmd_vel_raw") in tuples
    assert ("cmd_vel", "cmd_vel_nav") in tuples
    assert isinstance(lifecycle_list, list)
    assert "velocity_smoother" in lifecycle_list
    assert "collision_monitor" in lifecycle_list

    with open(CM_YAML, "r", encoding="utf-8") as handle:
        cm_cfg = yaml.safe_load(handle)["collision_monitor"]["ros__parameters"]
    with open(DOCKING_L2_YAML, "r", encoding="utf-8") as handle:
        dk_cfg = yaml.safe_load(handle)["docking_node"]["ros__parameters"]
    assert dk_cfg["cmd_vel_topic"] == cm_cfg["cmd_vel_in_topic"] == "/cmd_vel_raw"
    assert cm_cfg["cmd_vel_out_topic"] == "/cmd_vel"


def test_rebar_table_world_and_taskmap_match_video_dimensions():
    yaml = pytest.importorskip("yaml")
    table_world = os.path.join(PKG_ROOT, "worlds", "laboratory_rebar_table.sdf")
    table_task = os.path.join(
        REPO_ROOT, "ranger_mini_v3_mission", "config", "target_rebar_table_task.yaml"
    )

    tree = ET.parse(table_world)
    root = tree.getroot()
    table = next(
        (m for m in root.findall("./world/model") if m.attrib.get("name") == "rebar_tying_table"),
        None,
    )
    assert table is not None

    links = {lk.attrib["name"]: lk for lk in table.findall("./link")}
    assert {"tabletop", "cart_frame", "rebar_grid_4x8"}.issubset(links.keys())

    top_pose = [float(v) for v in links["tabletop"].find("./pose").text.split()]
    top_size = [float(v) for v in links["tabletop"].find("./collision/geometry/box/size").text.split()]
    assert top_size == pytest.approx([1.60, 0.80, 0.03])
    assert top_pose[2] + 0.5 * top_size[2] == pytest.approx(0.33)

    grid_cols = links["rebar_grid_4x8"].findall("./collision")
    assert len(grid_cols) == 12  # 4 纵筋 + 8 横筋

    with open(table_task, "r", encoding="utf-8") as handle:
        raw_text = handle.read()
        task = yaml.safe_load(raw_text)
    assert "假设值" in raw_text
    assert task["frame_id"] == "target"
    assert task["extent"] == pytest.approx([1.60, 0.80, 0.41])
    assert len(task["nodes"]) == 32  # 4x8 交点
    assert task["target_prior"]["target_type"] == "flat"
    # V5 方案（总调度 2026-12-08 拍板，派工单 #15）：感知目标改为**台车下方金属框**，
    # 不再用台面/网片尺寸 —— 相机离地 0.23 m 低于台面板 z 0.300-0.330 m 会被台面板遮挡
    # （AIMemory/m2_2_offline_visibility_bz0.31.log）。因此这里改为核对**车框**几何。
    frame_pose = [float(v) for v in links["cart_frame"].find("./pose").text.split()]
    frame_size = [float(v) for v in links["cart_frame"].find("./collision/geometry/box/size").text.split()]
    assert task["target_prior"]["size"] == pytest.approx(
        {"x": frame_size[0], "y": frame_size[1], "z": 0.30})
    # 高度带必须罩住车框竖直面（世界 z 0.100-0.300），而不是台面板
    frame_bottom = frame_pose[2] - 0.5 * frame_size[2]
    frame_top = frame_pose[2] + 0.5 * frame_size[2]
    assert task["target_prior"]["z_min"] == pytest.approx(frame_bottom)
    assert task["target_prior"]["z_max"] > frame_top
    assert task["target_prior"]["z_min"] == pytest.approx(0.10)
    assert task["target_prior"]["z_max"] == pytest.approx(0.34)
    # 方案 A 支撑外廓先验（V5）：外框半尺寸略小于车框半尺寸，inner=0 无中空支撑面
    assert task["support_prior"]["enabled"] is True
    assert task["support_prior"]["target_id"] == "rebar_tying_table"
    assert task["support_prior"]["outer_half"] == pytest.approx(
        [0.5 * frame_size[0] - 0.0, 0.5 * frame_size[1] - 0.0])
    assert task["support_prior"]["inner_half"] == pytest.approx([0.0, 0.0])


def test_depth_projection_flu_axes_and_encodings():
    import numpy as np
    from ranger_mini_v3_sim_ext.depth_projection import (
        decode_depth_buffer,
        depth_image_to_flu_points,
        pack_flu_points_xyz,
    )

    # 3x3 测试图：主点 (cx=1, cy=1)，焦距 fx=fy=10
    img = np.zeros((3, 3), dtype=np.float32)
    img[1, 1] = 2.0   # 中心 -> (+2.0, 0.0, 0.0)
    img[0, 0] = 1.0   # 左上 (u=0<cx, v=0<cy) -> (+1.0, +0.1, +0.1)
    img[2, 2] = 9.0   # 超出 max_depth=6.0 -> 滤除

    decoded_f32 = decode_depth_buffer(img.tobytes(), 3, 3, "32FC1")
    pts = depth_image_to_flu_points(
        decoded_f32, fx=10.0, fy=10.0, cx=1.0, cy=1.0, decimation=1, min_depth=0.1, max_depth=6.0
    )
    assert pts.shape == (2, 3)
    np.testing.assert_allclose(pts[0], [1.0, 0.1, 0.1], atol=1e-6)
    np.testing.assert_allclose(pts[1], [2.0, 0.0, 0.0], atol=1e-6)

    # 16UC1 (mm) 解码一致性
    mm = np.array([[1500, 0], [0, 2500]], dtype=np.uint16)
    decoded_u16 = decode_depth_buffer(mm.tobytes(), 2, 2, "16UC1")
    np.testing.assert_allclose(decoded_u16, [[1.5, 0.0], [0.0, 2.5]], atol=1e-6)

    blob, count, step = pack_flu_points_xyz(pts)
    assert count == 2 and step == 12 and len(blob) == 24
