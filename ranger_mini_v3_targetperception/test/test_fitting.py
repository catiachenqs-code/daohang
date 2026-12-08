"""T1 目标感知拟合单测：竖放与平放网片在噪声、遮挡、半遮、偏角、先验偏差下的精度与尺寸校验。"""
from __future__ import annotations

import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_targetperception.cloud_ops import (  # noqa: E402
    pack_xyz_to_pointcloud2_fields,
    unpack_pointcloud2_xyz,
)
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    TYPE_FLAT,
    TYPE_VERTICAL,
    FitParams,
    SupportPriorSpec,
    TargetPriorSpec,
    fit_target,
    support_speed_ok,
)
from ranger_mini_v3_targetperception.se2 import angle_diff  # noqa: E402
from ranger_mini_v3_targetperception.synthetic import (  # noqa: E402
    make_flat_mesh_points,
    make_flat_support_points,
    make_vertical_mesh_points,
)

MAX_POS_ERR_M = 0.03
MAX_YAW_ERR_RAD = math.radians(2.0)


def _assert_pose_within(fit, truth):
    assert fit.ok, f"拟合失败：{fit.reason}"
    pos_err = math.hypot(fit.x - truth[0], fit.y - truth[1])
    yaw_err = abs(angle_diff(fit.yaw, truth[2]))
    assert pos_err <= MAX_POS_ERR_M, (
        f"位置误差超标：{pos_err:.4f} m > {MAX_POS_ERR_M} m (fit=({fit.x:.3f},{fit.y:.3f}), truth={truth})"
    )
    assert yaw_err <= MAX_YAW_ERR_RAD, (
        f"朝向误差超标：{math.degrees(yaw_err):.2f}° > 2.0° (fit={fit.yaw:.4f}, truth={truth[2]:.4f})"
    )


def _prior_vertical(true_pose, dx=0.0, dy=0.0, dyaw=0.0):
    return TargetPriorSpec(
        target_type=TYPE_VERTICAL,
        rough_x=true_pose[0] + dx,
        rough_y=true_pose[1] + dy,
        rough_yaw=true_pose[2] + dyaw,
        size_x=0.58,
        size_y=0.04,
        size_z=0.58,
        z_min=0.05,
        z_max=0.65,
    )


def _prior_flat(true_pose, dx=0.0, dy=0.0, dyaw=0.0, size_x=0.58, size_y=0.58):
    return TargetPriorSpec(
        target_type=TYPE_FLAT,
        rough_x=true_pose[0] + dx,
        rough_y=true_pose[1] + dy,
        rough_yaw=true_pose[2] + dyaw,
        size_x=size_x,
        size_y=size_y,
        size_z=0.52,
        z_min=0.45,
        z_max=0.60,
    )


@pytest.mark.parametrize("yaw_deg", [-30.0, 0.0, 30.0])
def test_vertical_nominal_noise_and_yaw_offsets(yaw_deg):
    truth = (2.80, 4.75, math.radians(yaw_deg))
    pts = make_vertical_mesh_points(truth, noise_sigma=0.008, n_outliers=8, seed=11)
    # 加地面与顶部无关点，验证高度带裁剪有效
    bg = np.array([[2.8, 4.75, 0.0], [2.8, 4.75, 1.2], [5.0, 5.0, 0.3]])
    pts = np.vstack([pts, bg])
    prior = _prior_vertical(truth, dx=0.18, dy=-0.22, dyaw=math.radians(-yaw_deg))
    fit = fit_target(pts, prior, FitParams())
    _assert_pose_within(fit, truth)


def test_vertical_30pct_occlusion_and_prior_offset_030():
    truth = (2.80, 4.75, math.radians(20.0))
    pts = make_vertical_mesh_points(
        truth, noise_sigma=0.008, occlusion_ratio=0.30, occlusion_side="center", seed=7
    )
    prior = _prior_vertical(truth, dx=0.21, dy=-0.21, dyaw=math.radians(-28.0))
    assert math.hypot(0.21, -0.21) >= 0.29
    fit = fit_target(pts, prior, FitParams())
    _assert_pose_within(fit, truth)


def test_vertical_half_visible_with_sensor_disambiguation():
    truth = (2.80, 4.75, math.radians(15.0))
    pts = make_vertical_mesh_points(
        truth, noise_sigma=0.006, visible_half="left", seed=5
    )
    # 传感器在 -u 端，看到左半段 [-0.29, 0.02]；prior 偏 0.25 m，靠 sensor_xy 消歧
    sensor_xy = (
        truth[0] - 1.2 * math.cos(truth[2]),
        truth[1] - 1.2 * math.sin(truth[2]),
    )
    prior = _prior_vertical(truth, dx=-0.25, dy=0.15)
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor_xy)
    _assert_pose_within(fit, truth)
    assert fit.partial is True


@pytest.mark.parametrize("yaw_deg", [-30.0, 0.0, 30.0])
def test_flat_nominal_noise_and_yaw_offsets(yaw_deg):
    truth = (4.00, 1.85, math.radians(yaw_deg))
    pts = make_flat_mesh_points(truth, noise_sigma=0.008, n_outliers=8, seed=19)
    # 加地面点与低于网面的角墩杂点，验证高度带过滤
    bg = np.array([[4.0, 1.85, 0.0], [4.0, 1.85, 0.25], [4.0, 1.85, 1.0]])
    pts = np.vstack([pts, bg])
    prior = _prior_flat(truth, dx=0.15, dy=-0.15, dyaw=math.radians(-yaw_deg))
    fit = fit_target(pts, prior, FitParams())
    _assert_pose_within(fit, truth)


def test_flat_30pct_occlusion_and_prior_offset_030():
    truth = (4.00, 1.85, math.radians(-25.0))
    pts = make_flat_mesh_points(
        truth, noise_sigma=0.008, occlusion_ratio=0.30, occlusion_mode="band", seed=23
    )
    # 先验平移偏 0.30 m，朝向偏 30°
    prior = _prior_flat(truth, dx=0.22, dy=0.20, dyaw=math.radians(30.0))
    assert math.hypot(0.22, 0.20) >= 0.297
    fit = fit_target(pts, prior, FitParams())
    _assert_pose_within(fit, truth)


def test_flat_half_visible_with_sensor_disambiguation():
    truth = (4.00, 1.85, math.radians(20.0))
    pts = make_flat_mesh_points(
        truth, noise_sigma=0.006, visible_half="near_x", seed=31
    )
    # 传感器在 -u 侧 1.1 m 处，仅看到近半侧 u in [-0.29, 0.02]
    sensor_xy = (
        truth[0] - 1.1 * math.cos(truth[2]),
        truth[1] - 1.1 * math.sin(truth[2]),
    )
    prior = _prior_flat(truth, dx=-0.20, dy=0.12, dyaw=math.radians(-20.0))
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor_xy)
    _assert_pose_within(fit, truth)
    assert fit.partial is True


def _wall_points(x0, x1, y, n_cols=60, z_range=(0.08, 0.62), n_rows=10):
    """构造一面竖直实心墙（世界系 y 平面）的点云。"""
    xs = np.linspace(x0, x1, n_cols)
    zs = np.linspace(z_range[0], z_range[1], n_rows)
    return np.array([[x, y, z] for x in xs for z in zs], dtype=float)


def test_vertical_rejects_short_wall_behind_prior():
    """目标后方一段“看起来尺寸合格”的墙段必须被先验门限否掉。

    复现 M2-1 case_2：北墙南表面距竖放网片先验约 0.65 m，墙段长度落在
    竖放尺寸容差内时，单次 RANSAC 会把它当成网片锁死（perc_err 0.87 m）。
    """
    truth = (2.80, 4.75, 0.0)
    prior = _prior_vertical(truth, dx=0.10, dy=-0.05)
    # 只有墙，没有网片：0.55 m 短墙段，长度/厚度校验都能过
    pts = _wall_points(2.60, 3.15, prior.rough_y + 0.65)
    fit = fit_target(pts, prior, FitParams())
    assert not fit.ok
    assert "先验" in fit.reason, fit.reason


def test_vertical_picks_target_with_dense_wall_behind():
    """稀疏网片 + 正后方大面实心墙：必须锁网片，不能锁墙。"""
    truth = (2.80, 4.75, 0.0)
    rebar = make_vertical_mesh_points(truth, noise_sigma=0.006, seed=5)[::4]
    wall = _wall_points(1.60, 4.00, 5.40, n_cols=70, n_rows=8)
    pts = np.vstack([rebar, wall])
    prior = _prior_vertical(truth, dx=0.10, dy=-0.05)
    fit = fit_target(pts, prior, FitParams())
    assert fit.ok, fit.reason
    # 绝不能落在墙上（y≈5.40）
    assert abs(fit.y - 5.40) > 0.30, (fit.x, fit.y)
    _assert_pose_within(fit, truth)


def test_wrong_size_rejected():
    # 真实点云尺寸 1.20 m，先验 0.58 m -> 尺寸校验必须失败
    truth = (4.00, 1.85, 0.0)
    pts = make_flat_mesh_points(truth, size_xy=(1.20, 1.20), seed=3)
    fit = fit_target(pts, _prior_flat(truth), FitParams())
    assert not fit.ok
    assert "超限" in fit.reason

    # 竖放目标过短（< 40% 先验）必须失败
    pts_short = make_vertical_mesh_points(truth, length=0.16, seed=4)
    fit_v = fit_target(pts_short, _prior_vertical(truth), FitParams())
    assert not fit_v.ok


def _support_block_points(center_xy, yaw, offset=0.26, side=0.20,
                          z_top=0.50, z_bottom=0.42, step=0.012):
    """实验室实景里的 4 个角墩（0.2x0.2 m 方块，顶面比网面低 0.02 m）可见面点云。

    网片躺在这 4 个墩上，墩外缘在 ±0.36 m，与网片包围盒并集可达 0.72 m；深度相机
    视点低于网面，高度带必然把墩的侧面与顶沿一并收进来。
    """
    h = 0.5 * side
    zs = np.arange(z_bottom, z_top + 1e-9, step)
    xs = np.arange(-h, h + 1e-9, step)
    pts = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cx = center_xy[0] + sx * offset
            cy = center_xy[1] + sy * offset
            for z in zs:
                for t in xs:                      # 两个竖向面（沿 x / 沿 y）
                    pts.append((cx + t, cy - h, z))
                    pts.append((cx + t, cy + h, z))
                    pts.append((cx - h, cy + t, z))
                    pts.append((cx + h, cy + t, z))
            for tx in xs:                         # 顶面
                for ty in xs:
                    pts.append((cx + tx, cy + ty, z_top))
    arr = np.asarray(pts, dtype=float)
    c, s = math.cos(yaw), math.sin(yaw)
    x = arr[:, 0] - center_xy[0]
    y = arr[:, 1] - center_xy[1]
    out = np.column_stack([c * x - s * y + center_xy[0],
                           s * x + c * y + center_xy[1],
                           arr[:, 2]])
    return out


def test_flat_support_blocks_do_not_bias_lock():
    """M2-1 case_1 实景复现：网片 + 4 个角墩 → 不得把偏 0.3 m 的位姿放进锁定。

    视点低于网面 0.29 m，网片只露出远端一条（far half）。表面层高度门（派工单 #9）
    启用后角墩点被剔除，该帧不再是"角墩胖盒"而是一个**半遮挡残片**：中心估计本身
    不可靠（_disambiguate_half_center 的已知局限），因此它必须被标记为 partial，
    由 tracker 的 require_full_frame_for_lock 双保险挡在锁定之外——这才是安全性质。
    """
    from ranger_mini_v3_targetperception.tracker import (
        OdomTargetTracker, TrackerParams)

    truth = (4.00, 1.85, 0.0)
    mesh = make_flat_mesh_points(truth, noise_sigma=0.005, visible_half="far_x", seed=61)
    blocks = _support_block_points(truth[:2], truth[2])
    pts = np.vstack([mesh, blocks])
    prior = _prior_flat(truth, dx=0.10, dy=0.05, dyaw=0.15)
    sensor_xy = (truth[0] - 1.05, truth[1] + 0.05)

    fit = fit_target(pts, prior, FitParams(flat_surface_layer_enable=True),
                     sensor_xy=sensor_xy)
    if fit.ok:
        assert fit.partial, (
            "半遮挡残片必须标记 partial，否则会被 require_full_frame_for_lock 放行锁定"
            f"（span=({fit.span_x:.3f},{fit.span_y:.3f})）")

    tracker = OdomTargetTracker(TrackerParams())
    for k in range(6):
        tracker.update_perception(float(k), fit)
    assert not tracker.locked, "半遮挡残片不得锁定"

    # 默认参数（表面层高度门关闭）下，本帧仍必须被尺寸校验否掉（0.72 m 胖盒）。
    default_fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor_xy)
    assert not default_fit.ok, default_fit.reason
    assert "超限" in default_fit.reason, default_fit.reason

    # 旧参数（关闭表面层高度门 + 0.25 容差）确实会放行一个胖盒：记录该机制，
    # 防止有人把容差调回去或把高度门关掉。
    loose = fit_target(
        pts, prior,
        FitParams(flat_size_tol_ratio=0.25, flat_surface_layer_enable=False),
        sensor_xy=sensor_xy)
    if loose.ok:
        assert max(loose.span_x, loose.span_y) > 0.58 * 1.12, loose.span_x


def test_flat_surface_layer_gate_removes_support_blocks():
    """派工单 #9：先验 size_z 驱动的表面层高度门必须剔掉角墩竖直面。

    同一份"网片 + 4 角墩"点云，开门后角墩点（z<=0.50）全部落在门外，中心误差
    必须显著小于关门时的结果；关门时角墩把包围盒撑胖、中心被拉偏。
    """
    truth = (4.00, 1.85, 0.0)
    mesh = make_flat_mesh_points(truth, noise_sigma=0.005, seed=67)
    blocks = _support_block_points(truth[:2], truth[2])
    pts = np.vstack([mesh, blocks])
    prior = _prior_flat(truth, dx=0.10, dy=0.05, dyaw=0.15)
    sensor_xy = (truth[0] - 1.05, truth[1] + 0.05)

    gated = fit_target(pts, prior, FitParams(flat_surface_layer_enable=True),
                       sensor_xy=sensor_xy)
    assert gated.ok, gated.reason
    err_gated = math.hypot(gated.x - truth[0], gated.y - truth[1])
    assert err_gated <= 0.05, f"表面层高度门未生效：err={err_gated:.3f} m"

    plain = fit_target(
        pts, prior, FitParams(flat_surface_layer_enable=False), sensor_xy=sensor_xy)
    err_plain = (math.hypot(plain.x - truth[0], plain.y - truth[1])
                 if plain.ok else float("inf"))
    assert err_plain > err_gated + 0.02, (err_plain, err_gated)


def test_flat_surface_layer_gate_never_starves():
    """高度门点数不足时必须回退全带，不能把稀疏帧饿死。"""
    from ranger_mini_v3_targetperception.fitting import _flat_surface_layer

    truth = (4.00, 1.85, 0.0)
    prior = _prior_flat(truth)
    params = FitParams()
    # 只有 3 个点落在表面层内（< flat_surface_layer_min_points=12）→ 必须原样返回
    sparse = np.array([[4.0, 1.85, 0.52], [4.1, 1.85, 0.52], [3.9, 1.85, 0.52],
                       [4.0, 1.90, 0.46], [4.0, 1.80, 0.47], [4.1, 1.90, 0.48]])
    assert _flat_surface_layer(sparse, prior, params).shape[0] == sparse.shape[0]

    # 开关关闭 / size_z 未给时不做任何过滤
    dense = np.vstack([np.column_stack([
        np.linspace(3.8, 4.2, 40), np.full(40, 1.85), np.full(40, 0.52)])])
    assert _flat_surface_layer(dense, prior, params).shape[0] == 40
    off = FitParams(flat_surface_layer_enable=False)
    mixed = np.vstack([dense, np.array([[4.0, 1.85, 0.46]])])
    assert _flat_surface_layer(mixed, prior, off).shape[0] == mixed.shape[0]
    no_z = TargetPriorSpec(target_type=TYPE_FLAT, rough_x=4.0, rough_y=1.85,
                           rough_yaw=0.0, size_x=0.58, size_y=0.58, size_z=0.0,
                           z_min=0.45, z_max=0.60)
    assert _flat_surface_layer(mixed, no_z, params).shape[0] == mixed.shape[0]


def test_flat_oversized_box_rejected():
    """0.72 m 的胖盒（角墩并集尺寸）必须按尺寸超限拒掉，不能锁成网片。"""
    truth = (4.00, 1.85, 0.0)
    pts = make_flat_mesh_points(truth, size_xy=(0.72, 0.72), seed=63)
    fit = fit_target(pts, _prior_flat(truth), FitParams())
    assert not fit.ok
    assert "超限" in fit.reason, fit.reason


def test_pointcloud2_unpack_roundtrip():
    xyz = np.array([[1.2, -0.5, 0.52], [2.0, 0.3, 0.52], [float("nan"), 0.0, 0.0]])
    blob, count, step = pack_xyz_to_pointcloud2_fields(xyz)
    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7),
        SimpleNamespace(name="y", offset=4, datatype=7),
        SimpleNamespace(name="z", offset=8, datatype=7),
    ]
    msg = SimpleNamespace(
        width=count, height=1, point_step=step, is_bigendian=False, fields=fields, data=blob
    )
    out = unpack_pointcloud2_xyz(msg)
    assert out.shape == (2, 3)
    assert np.allclose(out, xyz[:2], atol=1e-6)


# ---------------------------------------------------------------- 支撑竖直面反推中心（方案 A）

_SUPPORT_TRUTH = (4.00, 1.85, 0.0)
_SUPPORT_SENSOR_REL = (-1.25, 0.25)      # 目标系下传感器位置（低于网面、落在 +v 角墩 v 区间内）


def _support_scene(prior_dx=0.10, prior_dy=0.05, prior_yaw=0.15):
    pts = make_flat_support_points(_SUPPORT_TRUTH, sensor_xy=_SUPPORT_SENSOR_REL)
    prior = TargetPriorSpec(
        target_type=TYPE_FLAT,
        rough_x=_SUPPORT_TRUTH[0] + prior_dx,
        rough_y=_SUPPORT_TRUTH[1] + prior_dy,
        rough_yaw=prior_yaw,
        size_x=0.58, size_y=0.58, size_z=0.52, z_min=0.45, z_max=0.60,
    )
    sensor = (_SUPPORT_TRUTH[0] + _SUPPORT_SENSOR_REL[0],
              _SUPPORT_TRUTH[1] + _SUPPORT_SENSOR_REL[1])
    return pts, prior, sensor


def _support_spec():
    return SupportPriorSpec(outer_half_x=0.36, outer_half_y=0.36,
                            inner_half_x=0.16, inner_half_y=0.16)


def test_support_path_derives_center_from_vertical_faces():
    """声明支撑外廓时，中心必须由竖直面反推得到（不走包围盒中点）。"""
    pts, prior, sensor = _support_scene()
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor, support=_support_spec())
    assert fit.ok, fit.reason
    assert fit.reason == "ok_support"
    assert fit.partial is False
    err = math.hypot(fit.x - _SUPPORT_TRUTH[0], fit.y - _SUPPORT_TRUTH[1])
    assert err <= 0.05, f"支撑反推中心误差 {err:.4f} m > 0.05 m"
    assert abs(angle_diff(fit.yaw, _SUPPORT_TRUTH[2])) <= math.radians(6.0)


def test_support_path_self_estimates_yaw_beyond_prior():
    """朝向必须自估：先验 yaw 偏 15° 也不能把中心带偏。"""
    pts, prior, sensor = _support_scene(prior_dx=0.0, prior_dy=0.0,
                                        prior_yaw=math.radians(15.0))
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor, support=_support_spec())
    assert fit.ok, fit.reason
    err = math.hypot(fit.x - _SUPPORT_TRUTH[0], fit.y - _SUPPORT_TRUTH[1])
    assert err <= 0.05, f"先验 yaw 偏 15° 时中心误差 {err:.4f} m > 0.05 m"


@pytest.mark.parametrize("dx,dy", [(0.30, 0.0), (0.0, 0.30), (-0.30, -0.30)])
def test_support_path_robust_to_m2_4_perturbed_prior(dx, dy):
    """M2-4 扰动先验（±0.30 m / +15°）下仍须 ≤0.05 m（离线门禁同口径）。"""
    pts, prior, sensor = _support_scene(prior_dx=dx, prior_dy=dy,
                                        prior_yaw=math.radians(15.0))
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor, support=_support_spec())
    assert fit.ok, fit.reason
    err = math.hypot(fit.x - _SUPPORT_TRUTH[0], fit.y - _SUPPORT_TRUTH[1])
    assert err <= 0.05, f"扰动先验 ({dx:+.2f},{dy:+.2f}) 中心误差 {err:.4f} m > 0.05 m"


def test_support_declared_but_no_vertical_faces_never_falls_back():
    """声明支撑但本帧没有竖直面 → ok=False，绝不退化去锁表面残片。"""
    pts = make_flat_mesh_points(_SUPPORT_TRUTH, seed=7)
    prior = TargetPriorSpec(
        target_type=TYPE_FLAT, rough_x=4.10, rough_y=1.90, rough_yaw=0.15,
        size_x=0.58, size_y=0.58, size_z=0.52, z_min=0.45, z_max=0.60,
    )
    fit = fit_target(pts, prior, FitParams(), sensor_xy=(2.75, 2.10),
                     support=_support_spec())
    assert not fit.ok
    assert "支撑" in fit.reason, fit.reason


def test_no_support_declared_keeps_legacy_path():
    """未声明支撑（support=None）时必须 100% 走原有拟合路径。"""
    pts, prior, sensor = _support_scene()
    fit = fit_target(pts, prior, FitParams(), sensor_xy=sensor)
    assert fit.reason != "ok_support"


def test_support_path_can_be_disabled_by_param():
    """support_path_enable=False 时即使收到支撑先验也走原路径。"""
    pts, prior, sensor = _support_scene()
    params = FitParams(support_path_enable=False)
    fit = fit_target(pts, prior, params, sensor_xy=sensor, support=_support_spec())
    assert fit.reason != "ok_support"


@pytest.mark.parametrize("v,w,expected", [
    (0.0, 0.0, True),
    (0.049, 0.099, True),
    (0.06, 0.0, False),
    (0.0, 0.15, False),
])
def test_support_low_speed_gate(v, w, expected):
    assert support_speed_ok(v, w, FitParams()) is expected

