"""change_patch_logic 纯逻辑测试：状态机 / 清除语义 / 点云生成。"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.change_patch_logic import (  # noqa: E402
    PatchState, PileTracker, pile_cloud_points)


def ev(action, name, x=0.0, y=0.0, tag="material_pile"):
    return {"action": action, "name": name, "tag": tag,
            "pose": [x, y, 0.0, 0.0, 0.0, 0.0], "t": 1.0}


def test_spawn_move_delete():
    t = PatchState()
    assert t.apply(ev("spawn", "p1", 8.0, 2.6), "block_path") == ("p1", "spawn", True)
    assert t.piles["p1"]["x"] == 8.0
    assert t.active == 1
    t.apply(ev("move", "p1", 9.6, 4.3), "block_path")
    assert (t.piles["p1"]["x"], t.piles["p1"]["y"]) == (9.6, 4.3)
    assert t.apply(ev("delete", "p1"), "off_path") == ("p1", "delete", True)
    assert "p1" not in t.piles
    # 幂等：删除不存在的堆不炸
    assert t.apply(ev("delete", "p1"), "off_path") == ("p1", "delete", False)


def test_semantic_filter_removes_structure():
    """结构事件不仅不标，还要撤掉同名旧补丁（2026-10-17 修订）。"""
    t = PatchState()
    assert t.apply(ev("spawn", "wall", tag="structure"), "off_path")[1] == "ignored_tag"
    assert t.piles == {}
    t.apply(ev("spawn", "pile", 1.0, 1.0), "block_path")
    assert "pile" in t.piles
    assert t.apply(ev("move", "pile", 2.0, 2.0, tag="structure"),
                   "block_path")[1] == "ignored_tag"
    assert "pile" not in t.piles   # 不再是料堆 -> 旧补丁撤销


def test_off_path_move_clears_old_patch():
    """路径内 -> 路径外：旧位置不能继续发补丁（旧实现的幽灵 bug）。"""
    t = PatchState()
    t.apply(ev("spawn", "p", 8.0, 2.6), "block_path")
    assert t.active == 1
    name, status, changed = t.apply(ev("move", "p", 9.6, 4.3), "off_path")
    assert (name, status, changed) == ("p", "cleared_off_path", True)
    assert t.active == 0
    assert pile_cloud_points(t.piles, 0.29, 16, 0.2) == []


def test_corridor_clears_old_patch():
    """先被标过、后判为 corridor：必须撤销旧补丁，而不是保留。"""
    t = PatchState()
    t.apply(ev("spawn", "door", 5.7, 3.4), "block_path")
    assert t.active == 1
    name, status, changed = t.apply(ev("move", "door", 5.7, 3.35), "block_corridor")
    assert (name, status, changed) == ("door", "cleared_block_corridor", True)
    assert t.active == 0


def test_delete_clears_patch():
    t = PatchState()
    t.apply(ev("spawn", "p", 8.0, 2.6), "block_path")
    assert t.apply(ev("delete", "p"), "off_path")[2] is True
    assert t.active == 0


def test_blind_mode_tracks_all_material():
    """category=block_path 即盲补臂：不看位置，全部标记。"""
    t = PatchState()
    t.apply(ev("spawn", "a", 1.0, 1.0), "block_path")
    t.apply(ev("spawn", "b", 10.0, 5.0), "block_path")
    assert t.active == 2


def test_schema_guard():
    t = PatchState()
    assert t.apply({"action": "spawn", "pose": [1, 2]})[1] == "ignored_schema"
    assert t.apply({"name": "x", "pose": [1, 2]})[1] == "ignored_schema"
    assert t.apply(ev("teleport", "x"))[1] == "ignored_action"


def test_cloud_geometry():
    piles = {"p": {"x": 5.7, "y": 3.35, "tag": "material_pile", "patch": True}}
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


def test_patch_false_skipped():
    piles = {"p": {"x": 1.0, "y": 2.0, "tag": "material_pile", "patch": False}}
    assert pile_cloud_points(piles, 0.29, 16, 0.2) == []
