"""change_classifier 单测：三分类判定 + 门洞/路径/语义过滤。"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.change_classifier import (  # noqa: E402
    ChangeClassifier, dist_seg, make_classifier)


# patrol_a 的 4 个目标
GOALS = [(3.5, 3.2), (8.0, 4.4), (9.8, 1.3), (2.6, 2.2)]
SPAWN = (2.3, 2.4)
DOOR = (5.7, 3.4, 1.0)  # 门洞：中心 + 半宽

PATROL = [SPAWN] + GOALS


def ev(x, y, action="spawn", tag="material_pile"):
    return {"action": action, "name": "p", "tag": tag,
            "pose": [x, y, 0.0, 0.0, 0.0, 0.0]}


def test_dist_seg():
    assert dist_seg((0, 1), (0, 0), (1, 0)) == 1.0   # 垂足在线段上
    assert dist_seg((2, 0), (0, 0), (1, 0)) == 1.0   # 垂足在线段外
    assert dist_seg((0.5, 0), (0, 0), (1, 0)) == 0.0 # 点在线段上


def test_off_path():
    """远离所有路径的事件 → off_path / ignore。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    cat, conf, segs, strat = c.classify(ev(10.9, 5.0))  # NE 角，远离巡逻线
    assert cat == "off_path"
    assert strat == "ignore"
    assert segs == []


def test_block_path():
    """挡在任务路径上（非窄通道）→ block_path / patch。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    # (8.0, 1.4) 在 g2→g3 段附近（heavy 的 pile_h1 位置）
    cat, conf, segs, strat = c.classify(ev(8.2, 1.4))
    assert cat == "block_path"
    assert strat == "patch"
    assert len(segs) > 0


def test_block_corridor():
    """门洞内的事件 → block_corridor / suppress。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    cat, conf, segs, strat = c.classify(ev(5.7, 3.35))
    assert cat == "block_corridor"
    assert strat == "suppress"
    assert len(segs) > 0  # 门洞挡多段


def test_delete_always_ignore():
    """delete 事件不产生新障碍 → off_path。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    cat, _, _, strat = c.classify(ev(8.2, 1.4, action="delete"))
    assert cat == "off_path"
    assert strat == "ignore"


def test_structure_filtered():
    """结构类事件不动 → off_path。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    cat, _, _, strat = c.classify(ev(8.2, 1.4, tag="structure"))
    assert cat == "off_path"
    assert strat == "ignore"


def test_make_classifier():
    """工厂函数自动加出生点。"""
    c = make_classifier(GOALS, door_gaps=[DOOR])
    assert c.patrol[0] == SPAWN
    assert len(c.patrol) == 5
    # 出生点附近的事件挡段 0
    cat, _, segs, _ = c.classify(ev(2.4, 2.5))
    assert 0 in segs


def test_make_classifier_custom_spawn():
    """实车移植：spawn 参数可传实车出发位（缺省仍是仿真出生点）。"""
    c = make_classifier(GOALS, door_gaps=[DOOR], spawn=(0.0, 0.0))
    assert c.patrol[0] == (0.0, 0.0)
    assert len(c.patrol) == 5
    # 实车出生点附近的事件挡段 0（spawn→g1 段）
    cat, _, segs, _ = c.classify(ev(0.1, 0.1))
    assert 0 in segs
    assert cat == "block_path"


def test_corridor_priority():
    """门洞内的事件即使不挡路径段也应归 corridor（窄通道优先）。"""
    c = ChangeClassifier(PATROL, door_gaps=[DOOR])
    # 紧贴门洞边缘，可能不在任何路径段 0.9m 内
    cat, _, _, strat = c.classify(ev(6.5, 3.4))
    # (6.5, 3.4) 距门洞中心 0.8m < half_width 1.0 → corridor
    assert cat == "block_corridor"
    assert strat == "suppress"
