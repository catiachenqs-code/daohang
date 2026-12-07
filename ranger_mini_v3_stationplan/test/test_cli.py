"""CLI 的 TaskMap YAML 解析：平铺写法与任务层 position 写法必须读出同一结果。"""
import pytest

from ranger_mini_v3_stationplan.cli import task_from_mapping


def _data(nodes):
    return {
        "map_id": "t",
        "frame_id": "map",
        "destination": {"x": 1.0, "y": 2.0, "yaw": 0.5},
        "extent": [0.4, 0.2, 0.0],
        "nodes": nodes,
    }


def test_flat_and_position_node_formats_are_equivalent():
    flat = task_from_mapping(_data([
        {"id": 1, "x": 5.0, "y": 3.0, "z": 0.8},
        {"id": 2, "x": 5.6, "y": 3.0},
    ]))
    nested = task_from_mapping(_data([
        {"id": 1, "position": {"x": 5.0, "y": 3.0, "z": 0.8}},
        {"id": 2, "position": [5.6, 3.0, 0.0]},
    ]))
    assert flat.nodes == nested.nodes
    assert [(n.node_id, n.x, n.y, n.z) for n in nested.nodes] == [
        (1, 5.0, 3.0, 0.8), (2, 5.6, 3.0, 0.0)]


def test_destination_and_extent_parsed():
    task = task_from_mapping(_data([]))
    assert task.destination == pytest.approx((1.0, 2.0, 0.0))
    assert task.destination_yaw == pytest.approx(0.5)
    assert task.extent == pytest.approx((0.4, 0.2, 0.0))
    assert task.nodes == ()


def test_node_without_coordinates_raises():
    with pytest.raises(KeyError):
        task_from_mapping(_data([{"id": 1}]))
