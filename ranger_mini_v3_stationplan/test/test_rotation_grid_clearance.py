"""派工单 #14 第 2 项：占据栅格上的原地旋转安全包络测试。

背景：M2-2 / M2-4a / M2-4b 三组实跑都卡在世界坐标 (5.41~5.50, 2.84~2.87)，
根因是站位离世界隔断墙 wall_partition_south（x∈[5.60,5.80], y∈[1.30,2.30]）
只有 0.50~0.57 m < PolygonStop 外接圆 0.6124 m。stationplan 原有的旋转包络
只对**目标物理外廓/节点**度量，**不对占据栅格做旋转包络检查**，所以这类
"footprint 空闲但原地转向被停障卡死"的站位被放了出来。

本文件覆盖：
1. ``OccupancyGrid2D.is_free_disc`` 的几何语义（圆内不得有占据/未知格、
   半格保守、越界保守）；
2. ``generate_candidates`` 的三种强制范围（all / staging_only / layered）与
   off 的对照；
3. 参数校验与 yaml/默认值一致性。

几何约定：栅格 origin=(-3,-3)、res=0.05、120x120 -> 世界 x,y ∈ [-3,3]。
站位 (0.95, 0) 朝向 -x（bearing=0），预备位姿后退到 (1.55, 0)。
"""
import math

import numpy as np
import pytest

from ranger_mini_v3_stationplan.candidates import (CandidateParams, Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.occupancy import (OccupancyGrid2D,
                                                  TransformedOccupancyAdapter)
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

MODEL = AnnulusReachModel(r_min=0.0, r_max=2.0, z_min=-5.0, z_max=5.0,
                          arm_offset_x=0.25)
A = Target(1, 0.0, 0.0, 0.5)
RADIUS = 0.6124
MARGIN = 0.04
NEED = RADIUS + MARGIN          # 0.6524
GRID_MARGIN = 0.10
RES = 0.05
ORIGIN = (-3.0, -3.0)
SIZE = 120                      # 120 * 0.05 = 6 m -> [-3, 3]


def _grid(blocked_xy=()):
    """全自由栅格；``blocked_xy`` 里的世界坐标所在格置为占据。"""
    data = np.zeros((SIZE, SIZE), dtype=np.int8)
    for bx, by in blocked_xy:
        col = int(math.floor((bx - ORIGIN[0]) / RES))
        row = int(math.floor((by - ORIGIN[1]) / RES))
        data[row, col] = 100
    return OccupancyGrid2D(data=data, resolution=RES, origin=ORIGIN,
                           occupied_threshold=50, unknown_is_occupied=True,
                           half_length=0.40, half_width=0.35)


def _params(**kw):
    base = dict(distances=(0.95,), bearing_start_deg=-180.0,
                bearing_end_deg=180.0, bearing_step_deg=90.0,
                staging_offset=0.60, target_keepout_margin=0.10,
                target_box_clearance=0.12,
                rotation_clearance_radius=RADIUS,
                rotation_clearance_margin=MARGIN,
                rotation_grid_margin_m=GRID_MARGIN,
                rotation_grid_mode="off")
    base.update(kw)
    return CandidateParams(**base)


def _has(cands, x, y, tol=1e-6):
    return any(abs(c.x - x) < tol and abs(c.y - y) < tol for c in cands)


def _cands_with(grid, **kw):
    return generate_candidates([A], MODEL, _params(**kw), grid)


# ───────────────────────────── is_free_disc 几何 ─────────────────────────────
def test_free_disc_all_free():
    assert _grid().is_free_disc(1.5, 1.5, 0.7)


def test_free_disc_rejects_occupied_cell_inside():
    """占据格 x∈[1.00,1.05] y∈[1.50,1.55]：到 (1.5,1.5) 最近点距离 0.45。"""
    g = _grid([(1.0, 1.5)])
    assert not g.is_free_disc(1.5, 1.5, 0.7)
    assert g.is_free_disc(1.5, 1.5, 0.40)


def test_free_disc_is_conservative_on_half_cell():
    """方格**本身**与圆相交即判失败（比"格心落在圆内"更保守）。"""
    g = _grid([(1.0, 1.5)])
    # 最近点距离 0.45；格心距离 hypot(0.475, 0.025) = 0.4757
    assert not g.is_free_disc(1.5, 1.5, 0.46)   # 0.45 <= 0.46 -> 挡
    assert g.is_free_disc(1.5, 1.5, 0.44)      # 0.45 > 0.44 -> 放


def test_free_disc_treats_unknown_as_occupied_by_default():
    data = np.zeros((SIZE, SIZE), dtype=np.int8)
    col = int(math.floor((1.0 - ORIGIN[0]) / RES))
    row = int(math.floor((1.5 - ORIGIN[1]) / RES))
    data[row, col] = -1
    g = OccupancyGrid2D(data=data, resolution=RES, origin=ORIGIN,
                        unknown_is_occupied=True)
    assert not g.is_free_disc(1.5, 1.5, 0.7)
    g2 = OccupancyGrid2D(data=data, resolution=RES, origin=ORIGIN,
                         unknown_is_occupied=False)
    assert g2.is_free_disc(1.5, 1.5, 0.7)


def test_free_disc_rejects_out_of_map():
    g = _grid()
    assert not g.is_free_disc(-2.8, 0.0, 0.7)   # 圆越过地图左边界
    assert not g.is_free_disc(2.8, 0.0, 0.7)    # 圆越过地图右边界


def test_free_disc_zero_radius_is_free():
    assert _grid([(1.0, 1.5)]).is_free_disc(1.5, 1.5, 0.0)


def test_adapter_forwards_disc_to_grid_frame():
    g = _grid([(1.0, 1.5)])
    # 任务系原点 = 栅格系 (1.0, 0.0)，无旋转
    ad = TransformedOccupancyAdapter(g, Pose2D(1.0, 0.0, 0.0))
    # 任务系点 (0.5, 1.5) -> 栅格系 (1.5, 1.5)
    assert not ad.is_free_disc(0.5, 1.5, 0.7)
    assert ad.is_free_disc(0.5, 1.5, 0.40)


# ─────────────────────── generate_candidates 强制范围 ───────────────────────
# 墙格放在目标一侧 (0.40, 0.0)：格 x∈[0.40,0.45]，到站位 (0.95,0) 最近点距离 0.50，
# 不落在站位 footprint（x∈[0.55,1.35]）与预备位 footprint（x∈[1.15,1.95]）内。
WALL_NEAR_STATION = (0.40, 0.0)


def test_off_mode_keeps_station_near_wall():
    """对照：mode=off 时贴墙站位仍被放出（footprint 空闲但原地转向会被卡死）。"""
    grid = _grid([WALL_NEAR_STATION])
    assert _has(_cands_with(grid, rotation_grid_mode="off"), 0.95, 0.0)


def test_all_mode_rejects_station_near_wall():
    grid = _grid([WALL_NEAR_STATION])
    assert not _has(_cands_with(grid, rotation_grid_mode="all"), 0.95, 0.0)


def test_all_mode_keeps_station_far_from_wall():
    grid = _grid([WALL_NEAR_STATION])
    # 站位 (-0.95, 0) 在墙的另一侧：到墙格最近点 1.35 m > need + grid_margin
    assert _has(_cands_with(grid, rotation_grid_mode="all"), -0.95, 0.0)


def test_staging_only_mode_checks_staging_pose():
    """预备位姿 (1.55,0) 贴墙、站位 (0.95,0) 远离：off 保留，all/staging_only 剔除。

    墙格 (2.10, 0.0) -> 格 x∈[2.10,2.15]，到预备位最近点 0.55 m，到站位 1.15 m。
    """
    grid = _grid([(2.10, 0.0)])
    assert _has(_cands_with(grid, rotation_grid_mode="off"), 0.95, 0.0)
    assert not _has(_cands_with(grid, rotation_grid_mode="all"), 0.95, 0.0)
    assert not _has(_cands_with(grid, rotation_grid_mode="staging_only"),
                    0.95, 0.0)


def test_layered_mode_is_looser_than_all_at_station():
    """分层裕量：站位只按 need（不加地图裕量），预备位按 need + grid_margin。

    墙格 x∈[0.20,0.25] -> 到站位 (0.95,0) 最近点 0.70 m：
    need 0.6524 <= 0.70 < need + 0.10 = 0.7524。
    """
    grid = _grid([(0.20, 0.0)])
    assert NEED <= 0.70 < NEED + GRID_MARGIN
    assert not _has(_cands_with(grid, rotation_grid_mode="all"), 0.95, 0.0)
    assert _has(_cands_with(grid, rotation_grid_mode="layered"), 0.95, 0.0)


def test_grid_margin_participates():
    grid = _grid([(0.20, 0.0)])
    assert not _has(_cands_with(grid, rotation_grid_mode="all",
                                rotation_grid_margin_m=0.10), 0.95, 0.0)
    assert _has(_cands_with(grid, rotation_grid_mode="all",
                            rotation_grid_margin_m=0.0), 0.95, 0.0)


def test_legacy_adapter_without_is_free_disc_does_not_fake_safety():
    """旧栅格适配器没有 is_free_disc 时不假装安全（漏判而非误判）。"""

    class Legacy:
        def is_free_footprint(self, x, y, yaw, hl=None, hw=None):
            return True

        def clearance(self, x, y, max_radius):
            return max_radius

    cands = generate_candidates([A], MODEL,
                               _params(rotation_grid_mode="all"), Legacy())
    assert _has(cands, 0.95, 0.0)


def test_no_occupancy_means_no_grid_check():
    cands = generate_candidates([A], MODEL,
                               _params(rotation_grid_mode="all"), None)
    assert _has(cands, 0.95, 0.0)


def test_invalid_params_rejected():
    with pytest.raises(ValueError):
        _params(rotation_grid_margin_m=-0.01)
    with pytest.raises(ValueError):
        _params(rotation_grid_mode="everything")


def test_yaml_and_defaults_consistent():
    import os

    import yaml

    from ranger_mini_v3_stationplan.config import PARAM_DEFAULTS

    pkg_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    with open(os.path.join(pkg_root, "config", "stationplan.yaml"),
              "r", encoding="utf-8") as fh:
        params = yaml.safe_load(fh)["stationplan_node"]["ros__parameters"]
    assert float(params["rotation_grid_margin_m"]) == pytest.approx(
        float(PARAM_DEFAULTS["rotation_grid_margin_m"]))
    assert str(params["rotation_grid_mode"]) == str(
        PARAM_DEFAULTS["rotation_grid_mode"])
    assert str(params["rotation_grid_mode"]) in (
        "off", "all", "staging_only", "layered")
