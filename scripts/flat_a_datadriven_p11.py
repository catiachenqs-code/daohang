#!/usr/bin/env python3
"""派工单 #11 第一段：无真值窗口的数据驱动支撑竖直面反推中心（103 帧，H_const）。

与 scripts/flat_a_offline_p10.py 的本质差别：**彻底移除"期望平面 ±0.08 m 选点窗口"**。
本脚本的反推只用任务声明的支撑外廓（outer_half / inner_half）作为**面间偏移模型**，
面在哪里完全由数据决定：

1. 支撑点 = 先验高度带内 `z < size_z - 0.005` 的点（复用已落地的表面层分层）。
2. **朝向自估**：在 [0, pi/2) 上扫描候选 yaw，对 (u, v) 投影做直方图，
   取"尖峰度" Σcount² 最大者（竖直面的投影会在少数几个 bin 上聚集）；
   再用任务先验 rough_yaw 只做 **90° 对称消歧**（不拿 rough_yaw 直接投影）。
3. **正交平面聚类（关键）**：先按**局部法向**把支撑点分成"u 向竖直面 / v 向竖直面"两族
   （平面性 + |n_z|≤0.5 + 与轴夹角余弦 ≥0.7），再各自投影做一维峰检测。
   不分族的逐轴 Hough 会把"u 向竖直面的 v 向跨度（0.2 m 平台）"误当成 v 向面峰，
   产生同一帧多个等票解 → 只能靠先验破平局 → 先验扰动下必然选错（#11 第一段实测证伪）。
4. **面归属 + 可见性约束**：每个"检出峰 × 声明面偏移"给候选中心 c 投一票，
   且只有**相机位于该面外法向一侧**（n*(cam_proj-(c0+a)) > 0）该面才计票
   （外框面 n=sign(a)，内框面 n=-sign(a)，同心双矩形 = 环形实体）。
5. 峰必须尖锐（±1.5 bin 点数 ≥ ±0.06 m 点数的 60%）且 z 向有跨度（剔水平面）。
6. 多个等票候选中心时用**表面层粗中心**判别（表面层只当粗判别器，不当测量值）；
   判别不开（差 < 0.05 m）→ 整帧不产出。
7. 声明支撑但本帧检不出 → 返回 None → 观测 ok=False（tracker 保持锁定，不退化）。

验证：接入现有 tracker（gate_N2 + require_full_frame_for_lock）+ 仅低速帧
（|v|<0.05 m/s, |w|<0.10 rad/s）参与反推锁定。先验组：
  组 1 正常先验（rough 4.10,1.90,0.15）
  组 2/2b M2-4 扰动先验（+0.30 m x / +0.30 m y，均 +15°）
  组 3/3b 压力先验（+0.60 m x / -0.60 m y，均 ±30°）
放行门禁：锁定瞬间误差与末帧锁点误差均 ≤ 0.05 m，且无饿死。

用法：python3 scripts/flat_a_datadriven_p11.py [--dt 0.048] [--yaw-margin 1.15]
        [--near-window 0.75] [--c-range 0.60] [--roi-extra 0.0] [--all-frames] [--dump]
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi  # noqa: E402
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, FitResult, TargetPriorSpec, TYPE_FLAT)
from ranger_mini_v3_targetperception.se2 import (  # noqa: E402
    compose_se2, quat_to_yaw, transform_points_3d, transform_to_matrix44, wrap_angle)
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker, TrackerParams)

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
BASE_H = 0.31
SURFACE_Z = 0.52
TRUTH = np.array([4.00, 1.85])
TRUTH_YAW = 0.0
# M2-1 角墩声明（任务侧配置）：同心双矩形面框
OUTER_HALF = (0.36, 0.36)
INNER_HALF = (0.16, 0.16)

MIN_SUPPORT_PTS = 20
MIN_FACE_PTS = 8
FACE_TOL = 0.03
BIN_M = 0.02
PEAK_SHARP = 0.60        # 峰尖锐度：±1.5 bin 点数 / ±0.06 m 点数 的下限（剔平台状伪峰）
MIN_FACE_ZSPAN = 0.02    # 峰内点 z 向跨度（p95-p5）下限（竖直面必有高度跨度，水平面无）
NORMAL_RADIUS = 0.06     # 局部法向估计半径
ROI_EXTRA = 0.0          # 声明支撑外廓时建议额外加到 ROI 半径上的量（≈ outer_half）
NEAR_WINDOW = 0.75       # 峰检测的先验邻域半宽；需 ≥ |先验误差| + outer_half 才能不漏近侧面
C_RANGE = 0.60           # 候选中心搜索半宽；需 ≥ |先验误差| 上限才能覆盖真值


def _tf_mat(tf7):
    x, y, z, qx, qy, qz, qw = [float(v) for v in tf7]
    return transform_to_matrix44(x, y, z, qx, qy, qz, qw)


def _invert_se2(p):
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def load_frames(dt_shift):
    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    recs = []
    for i, path in enumerate(files):
        d = np.load(path, allow_pickle=False)
        pts = np.asarray(d["pts"], dtype=float)
        if pts.shape[0] == 0:
            continue
        tf_cam = np.asarray(d["tf_odom_cam"], dtype=float)
        tf_base = np.asarray(d["tf_odom_base"], dtype=float)
        tf_mo = np.asarray(d["tf_map_odom"], dtype=float)
        if not (np.all(np.isfinite(tf_cam)) and np.all(np.isfinite(tf_mo))):
            continue
        recs.append(dict(idx=i, pts=pts, stamp=float(d["stamp"]), tf_cam=tf_cam,
                         tf_base=tf_base, tf_mo=tf_mo))

    stamps = np.array([r["stamp"] for r in recs])
    xs = np.array([float(r["tf_cam"][0]) for r in recs])
    ys = np.array([float(r["tf_cam"][1]) for r in recs])
    yaws = np.unwrap(np.array([
        quat_to_yaw(float(r["tf_cam"][3]), float(r["tf_cam"][4]),
                    float(r["tf_cam"][5]), float(r["tf_cam"][6])) for r in recs]))

    out = []
    for r in recs:
        t_q = r["stamp"] - float(dt_shift)
        cx = float(np.interp(t_q, stamps, xs))
        cy = float(np.interp(t_q, stamps, ys))
        cyaw = float(np.interp(t_q, stamps, yaws))
        yaw_rec = quat_to_yaw(float(r["tf_cam"][3]), float(r["tf_cam"][4]),
                              float(r["tf_cam"][5]), float(r["tf_cam"][6]))
        pts_odom = transform_points_3d(r["pts"], _tf_mat(r["tf_cam"]))
        if abs(float(r["tf_base"][2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += BASE_H
        dyaw = cyaw - yaw_rec
        c, s = math.cos(dyaw), math.sin(dyaw)
        dx = pts_odom[:, 0] - float(r["tf_cam"][0])
        dy = pts_odom[:, 1] - float(r["tf_cam"][1])
        pts_odom = pts_odom.copy()
        pts_odom[:, 0] = c * dx - s * dy + cx
        pts_odom[:, 1] = s * dx + c * dy + cy
        odom_map = _invert_se2((float(r["tf_mo"][0]), float(r["tf_mo"][1]),
                                quat_to_yaw(float(r["tf_mo"][3]), float(r["tf_mo"][4]),
                                            float(r["tf_mo"][5]), float(r["tf_mo"][6]))))
        out.append(dict(idx=r["idx"], pts=pts_odom, odom_map=odom_map,
                        sensor=(cx, cy), stamp=r["stamp"], cam=(cx, cy, cyaw)))

    for k, f in enumerate(out):
        if k == 0 or k == len(out) - 1:
            f["v"], f["w"] = 0.0, 0.0
            continue
        dt = out[k + 1]["stamp"] - out[k - 1]["stamp"]
        if dt <= 1e-6:
            f["v"], f["w"] = 0.0, 0.0
            continue
        f["v"] = math.hypot(out[k + 1]["cam"][0] - out[k - 1]["cam"][0],
                            out[k + 1]["cam"][1] - out[k - 1]["cam"][1]) / dt
        f["w"] = abs(out[k + 1]["cam"][2] - out[k - 1]["cam"][2]) / dt
    return out


def make_prior(odom_map, rough_map):
    p = compose_se2(odom_map, rough_map)
    return TargetPriorSpec(target_type=TYPE_FLAT, rough_x=p[0], rough_y=p[1],
                           rough_yaw=p[2], size_x=SIZE[0], size_y=SIZE[1],
                           size_z=SURFACE_Z, z_min=Z_MIN, z_max=Z_MAX)


# ------------------------------------------------------------------ 朝向自估
def estimate_yaw(support_xy, rough_yaw, n_steps=180):
    """数据驱动主轴：最大化 (u, v) 投影直方图的尖峰度，再用 rough_yaw 做 90° 消歧。

    返回 (yaw, sharpness, margin)：``margin`` = 最优尖峰度 / 距最优 >10° 的次优尖峰度，
    用来判断朝向是否可信（近距只看到一两个残缺竖直面时尖峰度曲线会变平，margin→1）。
    """
    thetas = np.linspace(0.0, 0.5 * math.pi, n_steps, endpoint=False)
    sharps = np.zeros(n_steps)
    for i, th in enumerate(thetas):
        c, s = math.cos(th), math.sin(th)
        u = c * support_xy[:, 0] + s * support_xy[:, 1]
        v = -s * support_xy[:, 0] + c * support_xy[:, 1]
        sharp = 0.0
        for proj in (u, v):
            lo, hi = float(proj.min()), float(proj.max())
            if hi - lo < BIN_M:
                continue
            nb = int((hi - lo) / BIN_M) + 1
            cnt = np.bincount(np.floor((proj - lo) / BIN_M).astype(int), minlength=nb)
            sharp += float(np.sum(cnt.astype(float) ** 2))
        sharps[i] = sharp
    i_best = int(np.argmax(sharps))
    theta = float(thetas[i_best])
    d = np.abs(thetas - theta)
    d = np.minimum(d, 0.5 * math.pi - d)
    far = d > math.radians(10.0)
    second = float(sharps[far].max()) if np.any(far) else 0.0
    margin = float(sharps[i_best] / second) if second > 0 else float("inf")
    cands = [wrap_angle(theta + k * 0.5 * math.pi) for k in range(4)]
    yaw = min(cands, key=lambda a: abs(wrap_angle(a - rough_yaw)))
    return yaw, float(sharps[i_best]), margin


# ------------------------------------------------------------------ 一维 Hough 面归属
def hough_center(proj, z, faces, c_prior, cam_proj, c_range=None, step=0.005,
                 near_window=None):
    """一维投票 + 面法向可见性约束：检出峰 × 声明面偏移 → 候选中心。

    ``faces`` 为 [(偏移 a, 外法向符号 n)]：外框面 n = sign(a)，内框面 n = -sign(a)
    （同心双矩形 = 内外框之间的环形实体）。**只有相机位于面外法向一侧时该面才可能被
    看到**（n*(cam_proj - (c0+a)) > 0）——这条纯几何约束用来破除"中心平移后仍能匹配"
    的简并。

    **峰必须来自竖直面**：支撑高度带里同时含有角墩顶面（水平面），它在投影轴上是一段
    0.2 m 宽的"平台"，其上的随机局部极大会伪装成面峰。故每个峰要求：
      - 尖锐度：±1.5 bin 内的点数 ≥ ±0.06 m 内点数的 60%；
      - 竖直性：峰内点的 z 向跨度（p95-p5）≥ MIN_FACE_ZSPAN（竖直面必然有高度跨度，
        顶面则恒定在 z=顶面高度）。

    返回 (候选中心列表, 匹配面列表, 票数) 或 None。**候选中心列表可能含多个互相竞争
    的解**，由调用方用表面层粗中心判别；判别不开则整帧不产出。
    """
    if proj.size < MIN_FACE_PTS:
        return None
    if near_window is None:
        near_window = NEAR_WINDOW
    if c_range is None:
        c_range = C_RANGE
    near_prior = np.abs(proj - c_prior) <= near_window
    proj = proj[near_prior]
    z = z[near_prior]
    if proj.size < MIN_FACE_PTS:
        return None
    lo, hi = float(proj.min()), float(proj.max())
    nb = int((hi - lo) / BIN_M) + 1
    cnt = np.bincount(np.floor((proj - lo) / BIN_M).astype(int), minlength=nb)
    peaks = []
    for b in range(nb):
        if cnt[b] < MIN_FACE_PTS:
            continue
        left = cnt[b - 1] if b > 0 else 0
        right = cnt[b + 1] if b < nb - 1 else 0
        if cnt[b] >= left and cnt[b] >= right:
            centre = lo + (b + 0.5) * BIN_M
            narrow = np.abs(proj - centre) <= 1.5 * BIN_M
            if int(narrow.sum()) < MIN_FACE_PTS:
                continue
            med = float(np.median(proj[narrow]))
            narrow = np.abs(proj - med) <= 1.5 * BIN_M
            wide = np.abs(proj - med) <= 0.06
            if int(narrow.sum()) < PEAK_SHARP * int(wide.sum()):
                continue                      # 平台（水平顶面）→ 不是竖直面
            zz = z[narrow]
            if float(np.percentile(zz, 95) - np.percentile(zz, 5)) < MIN_FACE_ZSPAN:
                continue                      # z 向无跨度 → 水平面
            peaks.append(med)
    if not peaks:
        return None

    scored = []
    for c0 in np.arange(c_prior - c_range, c_prior + c_range + 1e-9, step):
        votes = 0
        inliers = 0
        for a, n in faces:
            pos = c0 + a
            if n * (cam_proj - pos) <= 0.0:      # 相机不在该面外法向一侧 → 不可见
                continue
            for pk in peaks:
                if abs(pk - pos) <= FACE_TOL:
                    votes += 1
                    inliers += int(np.sum(np.abs(proj - pos) <= FACE_TOL))
                    break
        scored.append((votes, inliers, float(c0)))
    max_votes = max(s[0] for s in scored)
    if max_votes == 0:
        return None

    # 最高票的所有候选按"面内中位数 − 声明偏移"精修，并把相邻候选聚成簇
    refined = []
    for votes, _inl, c0 in scored:
        if votes != max_votes:
            continue
        ests = []
        used = []
        for a, n in faces:
            pos = c0 + a
            if n * (cam_proj - pos) <= 0.0:
                continue
            near = np.abs(proj - pos) <= FACE_TOL
            if int(near.sum()) < MIN_FACE_PTS:
                continue
            ests.append(float(np.median(proj[near])) - a)
            used.append((a, int(near.sum())))
        if ests:
            refined.append((float(np.median(ests)), used))
    if not refined:
        return None
    refined.sort(key=lambda t: t[0])
    clusters = [[refined[0]]]
    for c, used in refined[1:]:
        if c - clusters[-1][-1][0] <= 0.05:
            clusters[-1].append((c, used))
        else:
            clusters.append([(c, used)])
    out = []
    for cl in clusters:
        cs = [c for c, _ in cl]
        used = cl[len(cl) // 2][1]
        out.append((float(np.median(cs)), used))
    return out, out[0][1], max_votes


def surface_mid(cropped, u_hat, v_hat):
    """表面层粗中心（只用于在竞争解之间判别，不作为测量值）。"""
    surf = cropped[cropped[:, 2] >= SURFACE_Z - 0.005]
    if surf.shape[0] < 12:
        return None
    u = surf[:, :2] @ u_hat
    v = surf[:, :2] @ v_hat
    return (0.5 * (float(np.percentile(u, 1)) + float(np.percentile(u, 99))),
            0.5 * (float(np.percentile(v, 1)) + float(np.percentile(v, 99))))


def _pick_candidate(cands, coarse):
    """在竞争解中选与表面层粗中心最接近者；分不开（差 < 0.05 m）返回 None。"""
    if len(cands) == 1:
        return cands[0]
    if coarse is None:
        return None
    ranked = sorted(cands, key=lambda t: abs(t[0] - coarse))
    if abs(ranked[0][0] - coarse) + 0.05 <= abs(ranked[1][0] - coarse):
        return ranked[0]
    return None


def _faces(outer, inner):
    """同心双矩形（环形实体）的可见面列表：[(偏移 a, 外法向符号 n)]。

    支撑结构是"内外框之间的环形实体"：外框面的外法向朝外（n = sign(a)），
    内框面的外法向朝中心（n = -sign(a)）。单框场景（inner_half = 0）只声明外框面。
    """
    faces = [(-float(outer), -1.0), (float(outer), +1.0)]
    if float(inner) > 1e-6:
        faces += [(-float(inner), +1.0), (float(inner), -1.0)]
    return faces


def classify_faces(xyz, u_hat, v_hat, radius=NORMAL_RADIUS):
    """按局部法向把支撑点分成"u 向竖直面 / v 向竖直面"两族（正交平面聚类）。

    这是逐轴 Hough 能否成立的前提：**u 向竖直面在 v 轴上是一段 0.2 m 宽的平台**，
    若不先按法向分族，平台边缘会被误当成 v 向面峰，产生"同一帧多个等票解"的简并。
    判据（纯几何、无场景硬编码）：
      - 邻域内点数 ≥ 5 且协方差次小特征值 ≥ 3×最小特征值（平面性，法向可定）；
      - 法向 z 分量 |n_z| ≤ 0.5（竖直面；角墩顶面等水平面直接剔除）；
      - 水平法向与 u_hat / v_hat 夹角余弦 ≥ 0.7 归入对应族。
    返回 label 数组：0=不可用，1=u 向竖直面，2=v 向竖直面。
    """
    n = xyz.shape[0]
    lab = np.zeros(n, dtype=np.int8)
    if n < 5:
        return lab
    d2 = ((xyz[:, None, :] - xyz[None, :, :]) ** 2).sum(-1)
    r2 = radius * radius
    for i in range(n):
        idx = np.flatnonzero(d2[i] <= r2)
        if idx.size < 5:
            continue
        P = xyz[idx] - xyz[idx].mean(0)
        w, vec = np.linalg.eigh(P.T @ P / idx.size)
        if w[1] < 3.0 * max(w[0], 1e-12):
            continue                      # 线状/散点：法向不可定
        nv = vec[:, 0]
        if abs(nv[2]) > 0.5:
            continue                      # 水平面（顶面）
        h = nv[:2] / max(1e-9, float(np.linalg.norm(nv[:2])))
        if abs(h @ u_hat) >= 0.7:
            lab[i] = 1
        elif abs(h @ v_hat) >= 0.7:
            lab[i] = 2
    return lab


def derived_center_datadriven(cropped, prior, sensor_xy, min_yaw_margin=1.0):
    """返回 (center_xy, yaw, 信息) 或 None（本帧检不出支撑竖直面 / 朝向不可信）。"""
    support = cropped[cropped[:, 2] < SURFACE_Z - 0.005]
    if support.shape[0] < MIN_SUPPORT_PTS:
        return None
    xy = support[:, :2]
    yaw, sharp, margin = estimate_yaw(xy, prior.rough_yaw)
    if margin < min_yaw_margin:
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    u_hat = np.array([c, s])
    v_hat = np.array([-s, c])
    lab = classify_faces(support, u_hat, v_hat)
    pts_u = support[lab == 1]
    pts_v = support[lab == 2]
    cam = np.asarray(sensor_xy, dtype=float)
    cam_u = float(cam @ u_hat)
    cam_v = float(cam @ v_hat)
    faces_u = _faces(OUTER_HALF[0], INNER_HALF[0])
    faces_v = _faces(OUTER_HALF[1], INNER_HALF[1])
    c_u_prior = float(np.array([prior.rough_x, prior.rough_y]) @ u_hat)
    c_v_prior = float(np.array([prior.rough_x, prior.rough_y]) @ v_hat)
    res_u = hough_center(pts_u[:, :2] @ u_hat, pts_u[:, 2], faces_u, c_u_prior, cam_u)
    res_v = hough_center(pts_v[:, :2] @ v_hat, pts_v[:, 2], faces_v, c_v_prior, cam_v)
    if res_u is None or res_v is None:
        return None
    cand_u, used_u, votes_u = res_u
    cand_v, used_v, votes_v = res_v
    coarse = surface_mid(cropped, u_hat, v_hat)
    pick_u = _pick_candidate(cand_u, None if coarse is None else coarse[0])
    pick_v = _pick_candidate(cand_v, None if coarse is None else coarse[1])
    if pick_u is None or pick_v is None:
        return None
    center = pick_u[0] * u_hat + pick_v[0] * v_hat
    return center, yaw, dict(n_support=int(support.shape[0]), sharp=sharp,
                             margin=margin, faces_u=pick_u[1], faces_v=pick_v[1],
                             n_u=int(pts_u.shape[0]), n_v=int(pts_v.shape[0]),
                             n_cand_u=len(cand_u), n_cand_v=len(cand_v),
                             votes_u=votes_u, votes_v=votes_v)


def run(frames, rough_map, label, low_speed_only=True, min_yaw_margin=1.0,
        post_lock_gate_m=None):
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m + ROI_EXTRA
    tp = TrackerParams()
    if post_lock_gate_m is not None:
        tp = TrackerParams(lock_hold_gate_m=float(post_lock_gate_m))
    tracker = OdomTargetTracker(tp)
    rows = []
    lock = None
    final = None
    for f in frames:
        prior = make_prior(f["odom_map"], rough_map)
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        dc = (derived_center_datadriven(cropped, prior, f["sensor"],
                                        min_yaw_margin=min_yaw_margin)
              if cropped.shape[0] >= 30 else None)
        slow = (f["v"] < 0.05 and f["w"] < 0.10)
        usable = dc is not None and (slow or not low_speed_only)
        if dc is not None:
            center, yaw, info = dc
            err = float(np.linalg.norm(center - TRUTH))
            rows.append(dict(idx=f["idx"], err=err, yaw=yaw, v=f["v"], w=f["w"],
                             static=(f["v"] < 0.02 and f["w"] < 0.05),
                             n=info["n_support"], margin=info["margin"],
                             faces_u=info["faces_u"], faces_v=info["faces_v"]))
        else:
            rows.append(dict(idx=f["idx"], err=None, v=f["v"], w=f["w"],
                             static=(f["v"] < 0.02 and f["w"] < 0.05), n=0,
                             margin=None, faces_u=[], faces_v=[]))
        if usable:
            fit = FitResult(ok=True, x=float(center[0]), y=float(center[1]),
                            yaw=float(yaw), confidence=0.8, span_x=SIZE[0],
                            span_y=SIZE[1], n_inliers=40,
                            var_xy=params.base_sigma_xy_m ** 2,
                            var_yaw=params.base_sigma_yaw_rad ** 2,
                            partial=False, reason="ok")
        else:
            fit = FitResult(ok=False, reason="no_support_face")
        tracker.update_perception(float(f["idx"]), fit)
        if tracker.locked and lock is None:
            t = tracker.target_in_odom
            lock = (f["idx"], math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1]))
        if tracker.locked:
            t = tracker.target_in_odom
            final = math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1])

    ok_rows = [r for r in rows if r["err"] is not None]
    errs = np.array([r["err"] for r in ok_rows]) if ok_rows else np.array([np.nan])
    yaws = np.array([r["yaw"] for r in ok_rows]) if ok_rows else np.array([np.nan])
    print("=== %s" % label)
    print("    可反推帧 %d/%d | err mean=%.3f p50=%.3f p95=%.3f max=%.3f"
          % (len(ok_rows), len(rows), np.nanmean(errs), np.nanpercentile(errs, 50),
             np.nanpercentile(errs, 95), np.nanmax(errs)))
    if ok_rows:
        dyaw = np.array([abs(wrap_angle(y - TRUTH_YAW)) for y in yaws])
        print("    自估 yaw 误差: mean=%.3f p95=%.3f max=%.3f rad"
              % (dyaw.mean(), np.percentile(dyaw, 95), dyaw.max()))
        nf = np.array([len(r["faces_u"]) + len(r["faces_v"]) for r in ok_rows])
        print("    每帧匹配面数: mean=%.2f min=%d max=%d"
              % (nf.mean(), nf.min(), nf.max()))
        mg = np.array([r["margin"] for r in ok_rows])
        print("    朝向尖峰度 margin: min=%.2f p50=%.2f max=%.2f"
              % (mg.min(), np.percentile(mg, 50), mg.max()))
        slow_rows = [r for r in ok_rows if r["v"] < 0.05 and r["w"] < 0.10]
        if slow_rows:
            se = np.array([r["err"] for r in slow_rows])
            print("    低速帧(%d) err: mean=%.3f p95=%.3f max=%.3f"
                  % (len(slow_rows), se.mean(), np.percentile(se, 95), se.max()))
    if lock:
        print("    tracker 首锁 idx=%d 锁定瞬间 err=%.3f | 末帧锁点 err=%.3f"
              % (lock[0], lock[1], final))
    else:
        print("    tracker 未锁定（饿死）")
    return dict(label=label, n=len(ok_rows),
                mean=float(np.nanmean(errs)), p95=float(np.nanpercentile(errs, 95)),
                lock_idx=lock[0] if lock else None,
                lock_err=lock[1] if lock else None, final=final)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", type=float, default=0.048)
    ap.add_argument("--yaw-margin", type=float, default=1.0,
                    help="朝向尖峰度显著性门限（best/次优），低于则本帧不产出观测")
    ap.add_argument("--post-lock-gate", type=float, default=None,
                    help="支撑路径锁定后紧门限 lock_hold_gate_m（缺省用 0.08）")
    ap.add_argument("--dump", action="store_true")
    ap.add_argument("--rough", nargs=3, type=float, default=None,
                    help="只跑这一组先验 (x y yaw)，用于单组诊断")
    ap.add_argument("--all-frames", action="store_true",
                    help="关闭低速门控（全部可反推帧都参与锁定），仅用于对照")
    ap.add_argument("--roi-extra", type=float, default=0.0,
                    help="额外加到 ROI 半径上的量（声明支撑外廓时建议 = outer_half）")
    ap.add_argument("--near-window", type=float, default=None,
                    help="峰检测的先验邻域半宽（缺省 0.75；需 ≥ |先验误差| + outer_half）")
    ap.add_argument("--c-range", type=float, default=None,
                    help="候选中心搜索半宽（缺省 0.60；需 ≥ |先验误差| 上限）")
    args = ap.parse_args()
    global ROI_EXTRA, NEAR_WINDOW, C_RANGE
    ROI_EXTRA = float(args.roi_extra)
    if args.near_window is not None:
        NEAR_WINDOW = float(args.near_window)
    if args.c_range is not None:
        C_RANGE = float(args.c_range)
    frames = load_frames(args.dt)
    print("frames=%d dt=%.3f（TF 时间戳补偿）" % (len(frames), args.dt))

    if args.dump:
        params = FitParams()
        roi = 0.75 * max(SIZE) + params.roi_margin_m + ROI_EXTRA
        prior_map = tuple(args.rough) if args.rough else (4.10, 1.90, 0.15)
        print("%-5s %-6s %-6s %-7s %-16s %-8s %s"
              % ("idx", "|v|", "|w|", "n_sup", "中心偏移(u,v)", "err", "匹配面"))
        for f in frames:
            prior = make_prior(f["odom_map"], prior_map)
            cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                          center_xy=(prior.rough_x, prior.rough_y),
                                          roi_radius=roi)
            dc = (derived_center_datadriven(cropped, prior, f["sensor"],
                                            min_yaw_margin=args.yaw_margin)
                  if cropped.shape[0] >= 30 else None)
            if dc is None:
                continue
            center, yaw, info = dc
            print("%-5d %-6.3f %-6.3f %-7d (%+.3f,%+.3f)   %.3f  u%s v%s yaw=%.3f margin=%.2f"
                  % (f["idx"], f["v"], f["w"], info["n_support"],
                     center[0] - TRUTH[0], center[1] - TRUTH[1],
                     float(np.linalg.norm(center - TRUTH)),
                     [a for a, _ in info["faces_u"]], [a for a, _ in info["faces_v"]],
                     yaw, info["margin"]))

    groups = [
        ("组 1 正常先验 rough=(4.10,1.90,0.15)", (4.10, 1.90, 0.15)),
        ("组 2 M2-4 扰动 +0.30 m(x) / +15°", (4.40, 1.90, 0.15 + math.radians(15.0))),
        ("组 2b M2-4 扰动 +0.30 m(y) / +15°", (4.10, 2.20, 0.15 + math.radians(15.0))),
        ("组 3 压力先验 +0.60 m(x) / +30°", (4.70, 1.90, 0.15 + math.radians(30.0))),
        ("组 3b 压力先验 -0.60 m(y) / -30°", (4.10, 1.30, 0.15 - math.radians(30.0))),
    ]
    if args.rough:
        groups = [("自定义先验 rough=(%.2f,%.2f,%.3f)"
                   % (args.rough[0], args.rough[1], args.rough[2]),
                   (args.rough[0], args.rough[1], args.rough[2]))]
    summary = []
    for label, rough in groups:
        summary.append(run(frames, rough, label,
                           low_speed_only=not args.all_frames,
                           min_yaw_margin=args.yaw_margin,
                           post_lock_gate_m=args.post_lock_gate))
    print("=== 汇总（放行门禁：锁定瞬间与末帧锁点误差均 ≤ 0.05 且无饿死）")
    print("%-34s %-8s %-8s %-8s %-10s %-10s %-8s"
          % ("先验组", "可反推", "mean", "p95", "首锁idx", "锁定瞬间", "末帧"))
    for r in summary:
        print("%-34s %-8d %-8.3f %-8.3f %-10s %-10s %-8s"
              % (r["label"], r["n"], r["mean"], r["p95"],
                 "-" if r["lock_idx"] is None else r["lock_idx"],
                 "饿死" if r["lock_err"] is None else "%.3f" % r["lock_err"],
                 "-" if r["final"] is None else "%.3f" % r["final"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
