"""占据栅格 footprint / clearance 测试（合成栅格，非真实地图）。"""
import numpy as np
import pytest

from ranger_mini_v3_stationplan.occupancy import OccupancyGrid2D


def make_grid(width=200, height=200, resolution=0.1, origin=(-5.0, -5.0)):
    return OccupancyGrid2D(
        data=np.zeros((height, width), dtype=np.int8),
        resolution=resolution,
        origin=origin,
    )


def set_cell(grid, x, y, value=100):
    col, row = grid.world_to_cell(x, y)
    grid.data[row, col] = value


def test_free_and_occupied_point():
    grid = make_grid()
    set_cell(grid, 0.25, 0.25)
    assert grid.is_free_point(1.0, 1.0) is True
    assert grid.is_free_point(0.25, 0.25) is False
    # 地图外视为不可通行
    assert grid.is_free_point(-6.0, 0.0) is False


def test_footprint_free_and_blocked():
    grid = make_grid()
    set_cell(grid, 0.25, 0.25)
    # 半长 0.40、半宽 0.35 的矩形在 (1.0, 1.0) 处不碰 (0.25,0.25)
    assert grid.is_free_footprint(1.0, 1.0, 0.0) is True
    # (0.5,0.5) 处矩形 x∈[0.1,0.9]、y∈[0.15,0.85]，覆盖障碍格中心
    assert grid.is_free_footprint(0.5, 0.5, 0.0) is False


def test_footprint_yaw_matters():
    grid = make_grid()
    set_cell(grid, 1.55, 1.0)
    # 车头朝 +X：(1.0,1.0) 的 x 范围 [0.6,1.4]，不碰 1.55
    assert grid.is_free_footprint(1.0, 1.0, 0.0) is True
    # 车头朝 +Y 且位于 (1.25,1.0)：x 半宽 0.35 -> [0.9,1.6]，覆盖 1.55
    assert grid.is_free_footprint(1.25, 1.0, 1.5707963267948966) is False


def test_footprint_outside_map_rejected():
    grid = make_grid()
    # 矩形角越过地图左边界（origin x=-5），即使没有障碍也判失败
    assert grid.is_free_footprint(-4.9, 0.0, 0.0) is False


def test_unknown_cell_policy():
    grid = make_grid()
    set_cell(grid, 0.55, 0.55, value=-1)
    assert grid.is_free_point(0.55, 0.55) is False
    permissive = OccupancyGrid2D(
        data=grid.data.copy(), resolution=0.1, origin=(-5.0, -5.0),
        unknown_is_occupied=False)
    assert permissive.is_free_point(0.55, 0.55) is True


def test_clearance_capped():
    grid = make_grid()
    set_cell(grid, 0.25, 0.25)
    # 点 (0.5,0.25) 到障碍格中心 (0.25,0.25) 距离 0.25
    assert grid.clearance(0.5, 0.25, 0.5) == pytest.approx(0.25)
    # 远点 (1.0,1.0) 距离 sqrt(2)*0.75=1.0607，被上限截到 0.5
    assert grid.clearance(1.0, 1.0, 0.5) == pytest.approx(0.5)
