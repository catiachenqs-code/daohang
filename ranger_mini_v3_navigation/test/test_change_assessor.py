"""change_assessor 单测：三档判定 + 重建区域 + 航点生成。"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.change_assessor import ChangeAssessor, ev


def test_no_change():
    a = ChangeAssessor()
    tier, conf, reason, region = a.assess()
    assert tier == "light"
    assert "无活跃变化" in reason
    assert region is None


def test_light():
    """1~3 个事件 → 轻档"""
    a = ChangeAssessor()
    a.add_event(ev("p1", 8.0, 2.6))
    a.add_event(ev("p2", 9.6, 4.3))
    tier, _, reason, _ = a.assess()
    assert tier == "light"
    assert "costmap" in reason


def test_mid():
    """4~7 个事件 → 中档"""
    a = ChangeAssessor()
    for i in range(5):
        a.add_event(ev(f"p{i}", 5.0 + i, 2.0))
    tier, _, reason, _ = a.assess()
    assert tier == "mid"
    assert "lifelong" in reason


def test_heavy_by_count():
    """≥8 个事件 → 重档"""
    a = ChangeAssessor()
    for i in range(8):
        a.add_event(ev(f"p{i}", 4.0 + i * 0.5, 2.0))
    tier, conf, reason, region = a.assess()
    assert tier == "heavy"
    assert region is not None
    assert "8" in reason


def test_heavy_by_area():
    """影响面积 > 30% → 重档（即使事件数 < 8）"""
    a = ChangeAssessor(heavy_event_threshold=20)  # 抬高事件阈值，测试面积触发
    # 在房间两端各放一个事件 → 影响区域覆盖大半房间
    a.add_event(ev("p1", 2.0, 1.0))
    a.add_event(ev("p2", 10.0, 4.5))
    tier, conf, reason, region = a.assess()
    assert tier == "heavy"
    assert region is not None


def test_move_replaces_not_appends():
    """move 必须更新同名事件，不能把一次挪位记成两条（2026-10-17 修订）。"""
    a = ChangeAssessor(heavy_event_threshold=8)
    a.add_event(ev("p1", 8.0, 1.4, action="spawn"))
    a.add_event(ev("p1", 6.6, 4.0, action="move"))
    assert len(a.events) == 1
    assert (a.events[0]["x"], a.events[0]["y"]) == (6.6, 4.0)
    assert a.events[0]["action"] == "move"
