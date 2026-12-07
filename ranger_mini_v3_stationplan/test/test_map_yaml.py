"""真实实验室地图（``ranger_mini_v3_nav2/maps/lab.yaml``）读入与规划测试。

执行安排 P3 的验收：
1. 选 2 个确实空闲的目的地，要求 ``PlanStations`` 成功，且所有站位与预备位姿
   的 footprint 都空闲；
2. 目的地落在已占用格内，要求返回失败并写明原因。

坐标都在加载后核过：``data`` 取值 0 = 空闲、100 = 占据，格索引见每条注释。
注意 ``lab.pgm`` 是 2026-10 建图时的静态图，**不含钢筋笼**；笼体当目的地
处理，不要把它画进地图。
"""
import os

import numpy as np
import pytest

from ranger_mini_v3_stationplan.config import params_from_mapping
from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.occupancy import (OccupancyGrid2D,
                                                  from_map_yaml,
                                                  occupancy_from_pixels,
                                                  parse_map_yaml, read_pgm)
from ranger_mini_v3_stationplan.planner import TaskSpec, plan_stations

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
LAB_YAML = os.path.join(REPO_ROOT, "ranger_mini_v3_nav2", "maps", "lab.yaml")


@pytest.fixture(scope="module")
def lab():
    if not os.path.exists(LAB_YAML):
        pytest.skip("找不到 lab.yaml：%s" % LAB_YAML)
    return from_map_yaml(LAB_YAML)


# ────────────────────────────────────────────────────── 真实地图：元数据与语义
def test_lab_metadata(lab):
    """lab.yaml：202x93 格、0.05 m、原点 (1.13, 0.917)。"""
    assert (lab.width, lab.height) == (202, 93)
    assert lab.resolution == pytest.approx(0.05)
    assert lab.origin == pytest.approx((1.13, 0.917))


def test_lab_cell_values_in_range(lab):
    """trinary 图只应出现 0/100/-1，不应有 0..100 的中间值。"""
    values = set(int(v) for v in np.unique(lab.data))
    assert values <= {0, 100, -1}
    # 这张图没有未知格（205 灰度落在 free_thresh 0.25 以下）
    assert 0 in values and 100 in values


def test_lab_free_and_occupied_points(lab):
    """两个已知点的取值（格索引由 world_to_cell 反查）。"""
    # (3.00, 2.50) -> 格 (37, 31)，data=0
    col, row = lab.world_to_cell(3.0, 2.5)
    assert (col, row) == (37, 31)
    assert int(lab.data[row, col]) == 0
    assert lab.is_free_point(3.0, 2.5)
    # (5.605, 1.342) -> 格 (89, 8)，data=100（y≈1.34 的一段墙）
    col, row = lab.world_to_cell(5.605, 1.342)
    assert int(lab.data[row, col]) == 100
    assert not lab.is_free_point(5.605, 1.342)


# ────────────────────────────────────────────────────── 真实地图：规划成功
@pytest.mark.parametrize("destination", [(3.0, 2.5), (8.0, 2.0)])
def test_plan_succeeds_on_free_destination(lab, destination):
    """空闲目的地：(3.00, 2.50) 格(37,31)、(8.00, 2.00) 格(137,21)，均 data=0。"""
    reach, params = params_from_mapping({})
    task = TaskSpec(map_id="lab", frame_id="map",
                    destination=(destination[0], destination[1], 0.0))
    result = plan_stations(task, Pose2D(2.0, 2.0, 0.0), reach, params,
                           occupancy=lab)
    assert result.ok, result.message
    assert result.stations, "规划成功却没有任何站位"
    for station in result.stations:
        assert lab.is_free_footprint(station.x, station.y, station.yaw), (
            "站位 (%.3f, %.3f, %.3f) 的 footprint 压到障碍"
            % (station.x, station.y, station.yaw))
        assert lab.is_free_footprint(station.staging_x, station.staging_y,
                                     station.staging_yaw), (
            "预备位姿 (%.3f, %.3f, %.3f) 的 footprint 压到障碍"
            % (station.staging_x, station.staging_y, station.staging_yaw))


def test_plan_fails_on_occupied_destination(lab):
    """目的地 (5.605, 1.342) 格(89,8) data=100：必须失败并说明被占据。"""
    reach, params = params_from_mapping({})
    task = TaskSpec(map_id="lab", frame_id="map",
                    destination=(5.605, 1.342, 0.0))
    result = plan_stations(task, Pose2D(2.0, 2.0, 0.0), reach, params,
                           occupancy=lab)
    assert not result.ok
    assert "被占据" in result.message
    assert "5.61" in result.message and "1.34" in result.message
    assert result.stations == []


# ────────────────────────────────────────────────────── 合成数据：解析与语义
def _write_pgm_p5(path, pixels):
    height, width = pixels.shape
    header = b"P5\n%d %d\n255\n" % (width, height)
    with open(path, "wb") as handle:
        handle.write(header)
        handle.write(pixels.astype(np.uint8).tobytes())


def _write_pgm_p2(path, pixels):
    height, width = pixels.shape
    lines = ["P2", "%d %d" % (width, height), "255"]
    for row in pixels:
        lines.append(" ".join(str(int(v)) for v in row))
    with open(path, "w", encoding="ascii") as handle:
        handle.write("\n".join(lines) + "\n")


def test_pgm_rows_flip_into_grid(tmp_path):
    """图像顶行 = 占据、底行 = 空闲；栅格第 0 行应是地图底部（空闲）。"""
    pixels = np.array([[0, 0], [254, 254]], dtype=np.uint8)
    pgm = tmp_path / "m.pgm"
    yaml_path = tmp_path / "m.yaml"
    _write_pgm_p5(pgm, pixels)
    yaml_path.write_text(
        "image: m.pgm\nmode: trinary\nresolution: 1.0\n"
        "origin: [0.0, 0.0, 0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")

    grid = from_map_yaml(yaml_path)
    assert grid.data.shape == (2, 2)
    assert int(grid.data[0, 0]) == 0      # 底部：空闲
    assert int(grid.data[1, 0]) == 100    # 顶部：占据
    assert grid.is_free_point(0.5, 0.5)
    assert not grid.is_free_point(0.5, 1.5)


def test_pgm_ascii_matches_binary(tmp_path):
    pixels = np.array([[10, 200], [30, 254]], dtype=np.uint8)
    p5 = tmp_path / "a.pgm"
    p2 = tmp_path / "b.pgm"
    _write_pgm_p5(p5, pixels)
    _write_pgm_p2(p2, pixels)
    assert np.array_equal(read_pgm(p5)[0], read_pgm(p2)[0])
    assert read_pgm(p5)[1] == 255


def test_negate_flips_semantics(tmp_path):
    pixels = np.array([[0, 255]], dtype=np.uint8)
    direct = occupancy_from_pixels(pixels, 255, negate=0)
    negated = occupancy_from_pixels(pixels, 255, negate=1)
    # negate=0：0 是黑=占据；negate=1 反过来
    assert int(direct[0, 0]) == 100 and int(direct[0, 1]) == 0
    assert int(negated[0, 0]) == 0 and int(negated[0, 1]) == 100


def test_unknown_band_becomes_minus_one():
    """灰度落在两个阈值之间 -> -1（未知）；unknown_is_occupied 决定可通行性。"""
    pixels = np.array([[205]], dtype=np.uint8)  # prob = 0.196
    data = occupancy_from_pixels(pixels, 255, occupied_thresh=0.65,
                                 free_thresh=0.10)
    assert int(data[0, 0]) == -1
    grid = OccupancyGrid2D(data=data, resolution=0.1, origin=(0.0, 0.0),
                           unknown_is_occupied=True)
    assert not grid.is_free_cell(0, 0)
    grid_free = OccupancyGrid2D(data=data, resolution=0.1, origin=(0.0, 0.0),
                                unknown_is_occupied=False)
    assert grid_free.is_free_cell(0, 0)


def test_parse_map_yaml_requires_keys():
    with pytest.raises(ValueError, match="缺少必需键"):
        parse_map_yaml("image: x.pgm\n")


def test_parse_map_yaml_strips_comments_and_quotes():
    meta = parse_map_yaml(
        'image: "lab.pgm"  # 相对 yaml 目录\nresolution: 0.05\n'
        "origin: [1.13, 0.917, 0]\n")
    assert meta["image"] == "lab.pgm"
    assert meta["resolution"] == pytest.approx(0.05)
    assert meta["origin"] == pytest.approx([1.13, 0.917, 0.0])


def test_non_trinary_mode_rejected(tmp_path):
    pgm = tmp_path / "m.pgm"
    _write_pgm_p5(pgm, np.zeros((1, 1), dtype=np.uint8))
    yaml_path = tmp_path / "m.yaml"
    yaml_path.write_text(
        "image: m.pgm\nmode: raw\nresolution: 1.0\norigin: [0, 0, 0]\n",
        encoding="utf-8")
    with pytest.raises(ValueError, match="trinary"):
        from_map_yaml(yaml_path)
