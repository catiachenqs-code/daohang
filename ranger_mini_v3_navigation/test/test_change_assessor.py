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


# ---------------- region_waypoints（2026-10-28 补：此前零覆盖） ----------------

def test_waypoints_empty_without_events():
    """无事件 → 无航点（重档未触发时不该有扫描任务）。"""
    a = ChangeAssessor()
    assert a.region_waypoints() == []


def test_waypoints_grid_serpentine_exact():
    """单事件：网格点位置、间距、蛇形顺序逐点断言。

    事件 (9.0, 2.6)，房间内框 x[1.5,11.0] y[0.4,5.2]，margin=2.0
    → 区域 x[7.0,11.0] y[0.6,4.6]；spacing=2 → x∈{8.0,10.0}, y∈{1.6,3.6}。
    第 0 行左→右，第 1 行右→左（蛇形折返，少走回头路）。
    """
    a = ChangeAssessor()
    a.add_event(ev("p", 9.0, 2.6))
    wpts = a.region_waypoints(spacing=2.0)
    assert wpts == [(8.0, 1.6), (10.0, 1.6), (10.0, 3.6), (8.0, 3.6)]


def test_waypoints_clamped_to_room():
    """事件贴角：航点不许越出房间内框。

    注意只能断言内框本身——区域边界经 margin+clamp 取整后，航点可能
    距内框不足 spacing/2（如 x=10.1 距 11.0 仅 0.9），这是网格取整的
    既有行为，不是 bug；执行器侧的安全过滤负责避开已知障碍。
    """
    a = ChangeAssessor()
    a.add_event(ev("p", 10.8, 5.0))
    wpts = a.region_waypoints(spacing=2.0)
    assert wpts  # 至少一个点
    (rx_min, ry_min), (rx_max, ry_max) = a.room_bounds
    for x, y in wpts:
        assert rx_min < x < rx_max
        assert ry_min < y < ry_max


def test_waypoints_spacing_scales_count():
    """spacing 减半 → 网格密度×4（区域重建时长与精度的调节旋钮）。"""
    a = ChangeAssessor()
    a.add_event(ev("p", 9.0, 2.6))
    n2 = len(a.region_waypoints(spacing=2.0))
    n1 = len(a.region_waypoints(spacing=1.0))
    assert n2 == 4
    assert n1 > n2 * 3   # 1.0 间距应显著更密（边界取整，不苛求正好 4 倍）
