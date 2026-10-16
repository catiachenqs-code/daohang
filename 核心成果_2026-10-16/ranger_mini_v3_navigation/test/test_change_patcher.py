"""change_costmap_patcher 纯逻辑测试：事件状态机 / 点云生成 / 语义分档。"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.change_patch_logic import (  # noqa: E402
    PileTracker, pile_cloud_points)


def ev(action, name, x=0.0, y=0.0, tag="material_pile"):
    return {"action": action, "name": name, "tag": tag,
            "pose": [x, y, 0.0, 0.0, 0.0, 0.0], "t": 1.0}


def test_spawn_move_delete():
    t = PileTracker()
    assert t.apply(ev("spawn", "p1", 8.0, 2.6)) == ("p1", "spawn")
    assert t.piles["p1"]["x"] == 8.0
    t.apply(ev("move", "p1", 9.6, 4.3))
    assert (t.piles["p1"]["x"], t.piles["p1"]["y"]) == (9.6, 4.3)
    assert t.apply(ev("delete", "p1")) == ("p1", "delete")
    assert "p1" not in t.piles
    # 幂等：删除不存在的堆不炸
    assert t.apply(ev("delete", "p1")) == ("p1", "delete")


def test_semantic_filter():
    """tag 白名单外的事件整条忽略——结构不动，这是语义分档的开关。"""
    t = PileTracker()
    assert t.apply(ev("spawn", "wall", tag="structure"))[1] == "ignored_tag"
    assert t.piles == {}
    t.apply(ev("spawn", "pile", 1.0, 1.0))
    # move 把堆改成 structure？tag 按事件判——结构事件同样被滤
    assert t.apply(ev("move", "pile", 2.0, 2.0, tag="structure"))[1] == "ignored_tag"
    assert t.piles["pile"]["x"] == 1.0   # 原位不动


def test_schema_guard():
    t = PileTracker()
    assert t.apply({"action": "spawn", "pose": [1, 2]})[1] == "ignored_schema"
    assert t.apply({"name": "x", "pose": [1, 2]})[1] == "ignored_schema"
    assert t.apply(ev("teleport", "x"))[1] == "ignored_action"


def test_cloud_geometry():
    piles = {"p": {"x": 5.7, "y": 3.35, "tag": "material_pile"}}
    pts = pile_cloud_points(piles, radius=0.29, ring_points=16, z=0.2)
    assert len(pts) == 17   # 圆心 + 16 环点
    cx = pts[0]
    assert (cx[0], cx[1], cx[2]) == (5.7, 3.35, 0.2)
    ring = pts[1:]
    dists = {round(math.hypot(px - 5.7, py - 3.35), 6) for px, py, _ in ring}
    assert dists == {0.29}   # 所有环点等距
    assert max(p[2] for p in pts) == 0.2   # 单一平面高度


def test_empty_cloud():
    assert pile_cloud_points({}, 0.29, 16, 0.2) == []
