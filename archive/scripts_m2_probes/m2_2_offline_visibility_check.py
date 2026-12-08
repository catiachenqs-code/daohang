#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M2-2 零观测离线定位（派工单 #14 第 1 项）——纯离线只读诊断。

背景：M2-2（laboratory_rebar_table.sdf + target_rebar_table_task.yaml，32 节点）
跑出 perception_locked=false / max_confidence=0.0 / target_pose_odom=null，
即"感知零有效观测"，且当时**没有任何拒收日志**（零日志盲查）。

本脚本回答两个待验证假设（只读，不改任何源码/配置，不跑 Gazebo）：
  假设① 先验 size=(1.60,0.80) 与高度带内的网片 (1.40,0.60) 不匹配 → 被尺寸门拒收；
  假设② require_full_frame_for_lock=true 拒收 partial 帧 → 饿死锁定。

做法：
1. 按 SDF 的 rebar_tying_table 几何（台面板 / 车框 / 脚轮 / 4x8 钢筋网）采样表面点，
   得到世界系"全表面点云"；
2. 用 D435 深度相机外参（base_link 前 0.41 m、下 0.08 m；hfov 1.518 rad、640x480
   → vfov 1.2494 rad；clip 0.1~10 m）做视锥裁剪 + 射线遮挡（OBB slab 法）
   + 像素量化（z-buffer），得到"该站位实际可见点云"；
3. 把可见点云喂给**真实** fit_target（ranger_mini_v3_targetperception.fitting），
   逐站位、逐候选配置给出：是否 ok / 拒收原因 / span / partial / 中心误差；
4. 顺带回答"相机能否看到完整 1.60 m 帧"（任意站位距离下的几何上限）。

红线：只读；不改 fitting.py；不改任何 yaml；不跑 Gazebo；不写受保护包。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from typing import Dict, List, Optional, Tuple

import numpy as np

# 允许直接 import 包内纯 numpy 模块（fitting.py 不依赖 rclpy）
_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.abspath(os.path.join(_HERE, "..", "ranger_mini_v3_targetperception"))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    TYPE_FLAT, FitParams, SupportPriorSpec, TargetPriorSpec, fit_target)
from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi  # noqa: E402

# ----------------------------------------------------------------------------
# 场景真值 / 先验（与 target_rebar_table_task.yaml、laboratory_rebar_table.sdf 一致）
# ----------------------------------------------------------------------------
TRUTH_POSE = (3.60, 1.85, 0.0)                       # 世界系真值
PRIOR_POSE = (3.65, 1.90, 0.08)                      # 任务 yaml 的 rough_pose
PRIOR_SIZE = (1.60, 0.80, 0.41)
PRIOR_Z = (0.28, 0.48)
MESH_SIZE = (1.40, 0.60)                             # 假设①里的网片跨度
FRAME_SIZE = (1.54, 0.74)                            # 车框外廓（唯一"高"竖直面）

# D435 深度相机（ranger_mini_v3_with_arm.xacro）
CAM_FWD = 0.41          # base_link -> rslidar x
CAM_DOWN = 0.08         # rslidar -> d435_link z
CAM_HFOV = 1.518        # rad
CAM_W, CAM_H = 640, 480
CAM_NEAR, CAM_FAR = 0.10, 10.0
BASE_Z = 0.31           # 管线口径：node.py base_height_m=0.31（2D odom 的 base_link z=0）
CAM_Z = BASE_Z - CAM_DOWN

# node.py 的 FitParams 默认值（逐项对齐，勿改）
NODE_FIT_PARAMS = dict(
    roi_margin_m=0.65, denoise_cell_m=0.02, denoise_min_pts=3,
    ransac_thresh_m=0.025, ransac_iters=200, min_inliers=15,
    size_tol_ratio=0.25, flat_size_tol_ratio=0.12,
    flat_surface_layer_enable=False, flat_surface_layer_below_m=0.005,
    flat_surface_layer_above_m=0.030, flat_surface_layer_min_points=12,
    support_path_enable=True, support_min_support_pts=20,
    support_min_face_pts=8, support_face_tol_m=0.03, support_bin_m=0.02,
    support_peak_sharp=0.60, support_min_face_zspan_m=0.02,
    support_normal_radius_m=0.06, support_near_window_m=1.20,
    support_c_range_m=0.90, support_roi_extra_m=0.36,
    support_min_yaw_margin=1.15, support_low_speed_v=0.05,
    support_low_speed_w=0.10, support_confidence=0.80,
    support_consistency_check_enable=False, support_consistency_warn_m=0.30,
    min_visible_ratio=0.40, partial_span_ratio=0.88,
    max_thickness_margin_m=0.10, max_segment_gap_m=0.28, edge_band_m=0.03,
    prior_gate_normal_m=0.45, prior_gate_center_m=0.70, max_line_candidates=6,
    base_sigma_xy_m=0.015, base_sigma_yaw_rad=0.015,
)

# M2-2 实跑计划站位（mission_report_20261208_193503.json 的 station_nominal，
# 位于**先验 target 系**；机器人实际去的是 prior_pose ⊕ nominal）
STATIONS_PRIOR_FRAME = [
    (0, (-0.650, 1.052628, -1.047198)),
    (1, (-0.450, 1.052628, -1.047198)),
    (2, (-0.050, 1.052628, -1.047198)),
    (3, (1.452628, 0.450000, -2.617994)),
]


# ----------------------------------------------------------------------------
# SDF 几何解析 + 表面采样
# ----------------------------------------------------------------------------
def _rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def _pose_str(s: Optional[str], default=(0.0,) * 6) -> np.ndarray:
    if not s:
        return np.array(default, dtype=float)
    vals = [float(v) for v in s.split()]
    while len(vals) < 6:
        vals.append(0.0)
    return np.array(vals[:6], dtype=float)


class Primitive:
    """SDF box / cylinder 的 OBB 近似（圆柱按外接方柱做遮挡，略保守）。"""

    def __init__(self, name: str, kind: str, center: np.ndarray, rot: np.ndarray,
                 half: np.ndarray, radius: float = 0.0, length: float = 0.0):
        self.name = name
        self.kind = kind
        self.center = center
        self.rot = rot
        self.half = half
        self.radius = radius
        self.length = length

    def sample(self, spacing: float) -> np.ndarray:
        hx, hy, hz = (float(v) for v in self.half)
        pts: List[np.ndarray] = []
        if self.kind == "box":
            nx = max(2, int(round(2 * hx / spacing)) + 1)
            ny = max(2, int(round(2 * hy / spacing)) + 1)
            nz = max(2, int(round(2 * hz / spacing)) + 1)
            xs = np.linspace(-hx, hx, nx)
            ys = np.linspace(-hy, hy, ny)
            zs = np.linspace(-hz, hz, nz)
            # 6 个面
            for sign in (-1.0, 1.0):
                gx, gy = np.meshgrid(xs, ys, indexing="ij")
                pts.append(np.stack([gx.ravel(), gy.ravel(),
                                     np.full(gx.size, sign * hz)], axis=1))
                gx, gz = np.meshgrid(xs, zs, indexing="ij")
                pts.append(np.stack([gx.ravel(), np.full(gx.size, sign * hy),
                                     gz.ravel()], axis=1))
                gy, gz = np.meshgrid(ys, zs, indexing="ij")
                pts.append(np.stack([np.full(gy.size, sign * hx), gy.ravel(),
                                     gz.ravel()], axis=1))
        else:  # cylinder：轴向 = 局部 z
            n_th = max(8, int(round(2 * math.pi * self.radius / spacing)))
            n_l = max(2, int(round(self.length / spacing)) + 1)
            th = np.linspace(0.0, 2 * math.pi, n_th, endpoint=False)
            zz = np.linspace(-hz, hz, n_l)
            gt, gz = np.meshgrid(th, zz, indexing="ij")
            pts.append(np.stack([self.radius * np.cos(gt.ravel()),
                                 self.radius * np.sin(gt.ravel()),
                                 gz.ravel()], axis=1))
            n_r = max(2, int(round(self.radius / spacing)) + 1)
            rr = np.linspace(0.0, self.radius, n_r)
            gr, gt2 = np.meshgrid(rr, th, indexing="ij")
            for sign in (-1.0, 1.0):
                pts.append(np.stack([gr.ravel() * np.cos(gt2.ravel()),
                                     gr.ravel() * np.sin(gt2.ravel()),
                                     np.full(gr.size, sign * hz)], axis=1))
        local = np.vstack(pts)
        return local @ self.rot.T + self.center


def load_primitives(sdf_path: str, model_name: str) -> List[Primitive]:
    root = ET.parse(sdf_path).getroot()
    world = root.find("world") if root.tag != "world" else root
    prims: List[Primitive] = []
    for model in world.findall("model"):
        if model.get("name") != model_name:
            continue
        m_pose = _pose_str(model.findtext("pose"))
        m_rot = _rpy_to_mat(*m_pose[3:])
        m_pos = m_pose[:3]
        for link in model.findall("link"):
            l_pose = _pose_str(link.findtext("pose"))
            l_rot = _rpy_to_mat(*l_pose[3:])
            l_pos = l_pose[:3]
            for col in link.findall("collision"):
                c_pose = _pose_str(col.findtext("pose"))
                c_rot = _rpy_to_mat(*c_pose[3:])
                c_pos = c_pose[:3]
                rot = m_rot @ l_rot @ c_rot
                pos = m_pos + m_rot @ (l_pos + l_rot @ c_pos)
                geom = col.find("geometry")
                if geom is None:
                    continue
                box = geom.find("box")
                cyl = geom.find("cylinder")
                if box is not None:
                    size = [float(v) for v in box.findtext("size").split()]
                    prims.append(Primitive(
                        f"{link.get('name')}/{col.get('name')}", "box", pos, rot,
                        np.array(size, dtype=float) / 2.0))
                elif cyl is not None:
                    radius = float(cyl.findtext("radius"))
                    length = float(cyl.findtext("length"))
                    prims.append(Primitive(
                        f"{link.get('name')}/{col.get('name')}", "cylinder", pos, rot,
                        np.array([radius, radius, length / 2.0], dtype=float),
                        radius=radius, length=length))
    return prims


# ----------------------------------------------------------------------------
# 相机可见性（视锥 + 射线遮挡 + 像素量化）
# ----------------------------------------------------------------------------
def _occluded(cam: np.ndarray, pts: np.ndarray, prims: List[Primitive],
              eps: float = 1e-3, chunk: int = 200000) -> np.ndarray:
    """返回 bool 数组：True = 该点到相机的视线被任一 OBB 挡住。"""
    n = pts.shape[0]
    out = np.zeros(n, dtype=bool)
    d_world = pts - cam[None, :]
    for start in range(0, n, chunk):
        stop = min(n, start + chunk)
        d = d_world[start:stop]
        blocked = np.zeros(stop - start, dtype=bool)
        for pr in prims:
            o = (cam - pr.center) @ pr.rot          # 局部系原点
            dl = d @ pr.rot                         # 局部系方向
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (-pr.half[None, :] - o[None, :]) / dl
                t2 = (pr.half[None, :] - o[None, :]) / dl
            tmin = np.nanmax(np.minimum(t1, t2), axis=1)
            tmax = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin < 1.0 - eps)
            blocked |= hit
        out[start:stop] = blocked
    return out


def visible_cloud(prims: List[Primitive], base_pose: Tuple[float, float, float],
                  spacing: float, base_z: float = BASE_Z,
                  apply_pixel_quant: bool = True) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (可见点云 Nx3, 相机位置)。"""
    bx, by, byaw = base_pose
    c, s = math.cos(byaw), math.sin(byaw)
    cam = np.array([bx + CAM_FWD * c, by + CAM_FWD * s, base_z - CAM_DOWN], dtype=float)
    fwd = np.array([c, s, 0.0])
    right = np.array([-s, c, 0.0])
    up = np.array([0.0, 0.0, 1.0])

    all_pts = np.vstack([p.sample(spacing) for p in prims])
    rel = all_pts - cam[None, :]
    depth = rel @ fwd
    lat = rel @ right
    vz = rel @ up
    tan_h = math.tan(0.5 * CAM_HFOV)
    tan_v = tan_h * (CAM_H / CAM_W)
    in_fov = ((depth > CAM_NEAR) & (depth < CAM_FAR)
              & (np.abs(lat) <= depth * tan_h)
              & (np.abs(vz) <= depth * tan_v))
    pts = all_pts[in_fov]
    depth = depth[in_fov]
    lat = lat[in_fov]
    vz = vz[in_fov]
    if pts.shape[0] == 0:
        return pts, cam

    occ = _occluded(cam, pts, prims)
    pts = pts[~occ]
    depth = depth[~occ]
    lat = lat[~occ]
    vz = vz[~occ]
    if not apply_pixel_quant or pts.shape[0] == 0:
        return pts, cam

    # 像素量化（z-buffer）：每个像素只留最近点
    px = np.floor((lat / (depth * tan_h) * 0.5 + 0.5) * CAM_W).astype(np.int64)
    py = np.floor((0.5 - vz / (depth * tan_v) * 0.5) * CAM_H).astype(np.int64)
    px = np.clip(px, 0, CAM_W - 1)
    py = np.clip(py, 0, CAM_H - 1)
    key = py * CAM_W + px
    order = np.argsort(depth, kind="stable")
    key_sorted = key[order]
    _, first = np.unique(key_sorted, return_index=True)
    keep = order[first]
    return pts[keep], cam


# ----------------------------------------------------------------------------
# 候选配置评估
# ----------------------------------------------------------------------------
def make_params(**over) -> FitParams:
    kw = dict(NODE_FIT_PARAMS)
    kw.update(over)
    return FitParams(**kw)


def make_prior(size=PRIOR_SIZE, z=PRIOR_Z, pose=PRIOR_POSE) -> TargetPriorSpec:
    return TargetPriorSpec(
        target_type=TYPE_FLAT,
        rough_x=float(pose[0]), rough_y=float(pose[1]), rough_yaw=float(pose[2]),
        size_x=float(size[0]), size_y=float(size[1]), size_z=float(size[2]),
        z_min=float(z[0]), z_max=float(z[1]),
    )


def target_frame_span(pts: np.ndarray) -> Tuple[float, float, int]:
    """真值 target 系下的 (u 跨度, v 跨度, 带内点数)。"""
    if pts.shape[0] == 0:
        return 0.0, 0.0, 0
    u = pts[:, 0] - TRUTH_POSE[0]
    v = pts[:, 1] - TRUTH_POSE[1]
    return (float(np.percentile(u, 99) - np.percentile(u, 1)),
            float(np.percentile(v, 99) - np.percentile(v, 1)),
            int(pts.shape[0]))


def evaluate(pts: np.ndarray, cam: np.ndarray, prior: TargetPriorSpec,
             params: FitParams, support: Optional[SupportPriorSpec],
             require_full_frame: bool) -> Dict:
    sensor_xy = (float(cam[0]), float(cam[1]))
    fit = fit_target(pts, prior, params, sensor_xy=sensor_xy, support=support)
    out = {
        "ok": bool(fit.ok),
        "reason": str(fit.reason),
        "partial": bool(fit.partial),
        "confidence": round(float(fit.confidence), 4),
        "span": [round(float(fit.span_x), 4), round(float(fit.span_y), 4)],
        "n_inliers": int(fit.n_inliers),
    }
    if fit.ok:
        err = math.hypot(fit.x - TRUTH_POSE[0], fit.y - TRUTH_POSE[1])
        yaw_err = abs((fit.yaw - TRUTH_POSE[2] + math.pi) % (2 * math.pi) - math.pi)
        out["center_err_m"] = round(err, 4)
        out["yaw_err_rad"] = round(yaw_err, 4)
        out["lock_allowed"] = bool((not fit.partial) or (not require_full_frame))
    else:
        out["center_err_m"] = None
        out["yaw_err_rad"] = None
        out["lock_allowed"] = False
    return out


def band_stats(pts: np.ndarray, prior: TargetPriorSpec) -> Dict:
    cropped = crop_height_and_roi(
        pts, z_min=prior.z_min, z_max=prior.z_max,
        center_xy=(prior.rough_x, prior.rough_y),
        roi_radius=0.75 * max(prior.size_x, prior.size_y) + NODE_FIT_PARAMS["roi_margin_m"],
    )
    su, sv, n = target_frame_span(cropped)
    return {"n_in_band": n, "u_span_truth": round(su, 4), "v_span_truth": round(sv, 4)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sdf", default=os.path.join(
        _PKG_ROOT, "..", "ranger_mini_v3_sim_ext", "worlds",
        "laboratory_rebar_table.sdf"))
    ap.add_argument("--spacing", type=float, default=0.003)
    ap.add_argument("--base-z", type=float, default=BASE_Z,
                    help="base_link 离地高度（管线口径 0.31；Gazebo 实测约 0.32）")
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    global CAM_Z
    CAM_Z = float(args.base_z) - CAM_DOWN

    prims = load_primitives(os.path.abspath(args.sdf), "rebar_tying_table")
    print(f"[geom] 解析到 {len(prims)} 个碰撞体："
          + ", ".join(f"{p.name}({p.kind})" for p in prims))
    print(f"[cam] base_z={BASE_Z} cam_z={CAM_Z:.3f} hfov={CAM_HFOV} "
          f"vfov={2 * math.atan(math.tan(CAM_HFOV / 2) * CAM_H / CAM_W):.4f} "
          f"near={CAM_NEAR} far={CAM_FAR}")

    # 台面/车框/网面的关键高度（用于解释遮挡）
    for p in prims:
        if "tabletop" in p.name or "cart_frame" in p.name:
            zlo = p.center[2] - p.half[2]
            zhi = p.center[2] + p.half[2]
            print(f"[geom] {p.name}: x[{p.center[0]-p.half[0]:.2f},"
                  f"{p.center[0]+p.half[0]:.2f}] y[{p.center[1]-p.half[1]:.2f},"
                  f"{p.center[1]+p.half[1]:.2f}] z[{zlo:.3f},{zhi:.3f}]")

    variants = [
        ("V0_现状(size1.60x0.80,z0.28-0.48,full_frame=True)",
         make_prior(), make_params(), None, True),
        ("V1_假设①(size1.40x0.60网片)",
         make_prior(size=(MESH_SIZE[0], MESH_SIZE[1], 0.41)), make_params(), None, True),
        ("V2_假设②(现状+require_full_frame=False)",
         make_prior(), make_params(), None, False),
        ("V3_高度带改车框(size1.54x0.74,z0.10-0.34)",
         make_prior(size=(FRAME_SIZE[0], FRAME_SIZE[1], 0.30), z=(0.10, 0.34)),
         make_params(), None, True),
        ("V4_方案A(现状z带+support outer0.80/0.40)",
         make_prior(), make_params(),
         SupportPriorSpec(outer_half_x=0.80, outer_half_y=0.40,
                          inner_half_x=0.0, inner_half_y=0.0), True),
        ("V5_方案A(车框z带+support outer0.77/0.37)",
         make_prior(size=(FRAME_SIZE[0], FRAME_SIZE[1], 0.30), z=(0.10, 0.34)),
         make_params(),
         SupportPriorSpec(outer_half_x=0.77, outer_half_y=0.37,
                          inner_half_x=0.0, inner_half_y=0.0), True),
        ("V6_现状z带放宽到0.10-0.48(size仍1.60x0.80)",
         make_prior(z=(0.10, 0.48)), make_params(), None, True),
        ("V7_现状+min_visible_ratio=0.30(看下一道门是否接住)",
         make_prior(), make_params(min_visible_ratio=0.30), None, True),
    ]

    report: Dict = {"camera": {"base_z": BASE_Z, "cam_z": CAM_Z,
                               "hfov": CAM_HFOV, "near": CAM_NEAR, "far": CAM_FAR},
                    "stations": []}

    for sid, nominal in STATIONS_PRIOR_FRAME:
        # 机器人实际去的世界位姿 = 先验 target 系 ⊕ 计划站位
        px, py, pyaw = PRIOR_POSE
        c, s = math.cos(pyaw), math.sin(pyaw)
        wx = px + c * nominal[0] - s * nominal[1]
        wy = py + s * nominal[0] + c * nominal[1]
        wyaw = pyaw + nominal[2]
        pts, cam = visible_cloud(prims, (wx, wy, wyaw), args.spacing,
                                 base_z=float(args.base_z))
        dist_center = math.hypot(wx - TRUTH_POSE[0], wy - TRUTH_POSE[1])
        entry = {
            "station_id": sid,
            "world_pose": [round(wx, 4), round(wy, 4), round(wyaw, 4)],
            "dist_to_target_center_m": round(dist_center, 4),
            "cam": [round(float(cam[0]), 4), round(float(cam[1]), 4),
                    round(float(cam[2]), 4)],
            "n_visible_total": int(pts.shape[0]),
            "band": {},
            "variants": {},
        }
        for name, prior, params, support, full_frame in variants:
            entry["band"][name] = band_stats(pts, prior)
            entry["variants"][name] = evaluate(pts, cam, prior, params, support,
                                               full_frame)
        report["stations"].append(entry)

        print(f"\n=== 站 {sid} 世界位姿 ({wx:.3f},{wy:.3f},{wyaw:.3f}) "
              f"距目标中心 {dist_center:.3f} m | 可见点 {pts.shape[0]} ===")
        for name, _, _, _, _ in variants:
            b = entry["band"][name]
            v = entry["variants"][name]
            print(f"  {name}")
            print(f"     带内点数={b['n_in_band']} 真值系 u/v 跨度="
                  f"({b['u_span_truth']:.3f},{b['v_span_truth']:.3f})")
            print(f"     ok={v['ok']} reason={v['reason']!r} partial={v['partial']} "
                  f"span={v['span']} conf={v['confidence']} "
                  f"center_err={v['center_err_m']} yaw_err={v['yaw_err_rad']} "
                  f"lock_allowed={v['lock_allowed']}")

    # 几何上限：任意距离下，相机能否看到完整 1.60 m 帧？
    print("\n=== 完整帧几何上限（沿站 0 视线方向后退，观察 1.60x0.80 台面是否全进 FOV）===")
    sx, sy, syaw = report["stations"][0]["world_pose"]
    dx = TRUTH_POSE[0] - sx
    dy = TRUTH_POSE[1] - sy
    n = math.hypot(dx, dy)
    ux, uy = dx / n, dy / n
    corners = [(TRUTH_POSE[0] + a, TRUTH_POSE[1] + b)
               for a in (-0.80, 0.80) for b in (-0.40, 0.40)]
    tan_h = math.tan(0.5 * CAM_HFOV)
    for back in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.5):
        bx = sx - ux * back
        by = sy - uy * back
        yaw = math.atan2(uy, ux)
        camx = bx + CAM_FWD * math.cos(yaw)
        camy = by + CAM_FWD * math.sin(yaw)
        ok_all = True
        worst = 0.0
        for (cx, cy) in corners:
            rx, ry = cx - camx, cy - camy
            depth = rx * math.cos(yaw) + ry * math.sin(yaw)
            lat = abs(-rx * math.sin(yaw) + ry * math.cos(yaw))
            if depth <= CAM_NEAR:
                ok_all = False
                worst = max(worst, 9.9)
                continue
            ratio = lat / depth
            worst = max(worst, ratio)
            if ratio > tan_h:
                ok_all = False
        print(f"  后退 {back:.1f} m（站距中心 {n + back:.2f} m）："
              f"四角全进 FOV={ok_all} 最大 lat/depth={worst:.3f}（门限 {tan_h:.3f}）")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        print(f"\n[out] 已写 {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
