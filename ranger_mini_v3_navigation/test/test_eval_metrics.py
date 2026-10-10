"""Pure-Python eval metric tests (no ROS required), Windows/CI 可跑。"""
import math

import pytest

from ranger_mini_v3_navigation import eval_metrics as em


def test_path_length_skips_jumps():
    # 步长 1m 的低速采样流（显式阈值 2.0），中间插入 5m 瞬移不计
    # （默认 JUMP_M=0.5 按 ≥5Hz 真值流标定，1s 一步的慢流需显式放宽）
    samples = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0),
               (2.0, 6.0, 0.0), (3.0, 6.5, 0.0)]
    assert em.path_length(samples, jump=2.0) == pytest.approx(1.5)
    # 默认阈值下同数据：1m 步长也被视为跳变，只计最后 0.5m
    assert em.path_length(samples) == pytest.approx(0.5)


def test_pair_by_time_nearest_match():
    truth = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0)]
    est = [(0.98, 1.0, 0.0), (5.0, 9.9, 9.9)]   # 第二条无配对，丢弃
    pairs = em.pair_by_time(truth, est)
    assert len(pairs) == 1
    assert pairs[0][0] == (1.0, 0.0)
    assert pairs[0][1] == (1.0, 0.0)


def test_error_stats_values():
    pairs = [((0.0, 0.0), (1.0, 0.0)),      # err 1.0
             ((0.0, 0.0), (0.0, 3.0))]      # err 3.0
    s = em.error_stats(pairs)
    assert s["mean"] == pytest.approx(2.0)
    assert s["rms"] == pytest.approx(math.sqrt(5.0))
    assert s["max"] == pytest.approx(3.0)
    assert s["final"] == pytest.approx(3.0)
    assert s["n"] == 2


def test_error_stats_empty():
    assert em.error_stats([]) is None


def test_stall_when_active_and_static():
    # 10 秒原地不动 + cmd_vel 全程活跃 → 至少检出一次停滞
    samples = [(0.5 * i, 2.0, 3.0) for i in range(21)]
    active = [(0.0, 10.0)]
    incs = em.stall_incidents(samples, active, window=3.0, min_progress=0.05)
    assert len(incs) >= 1


def test_no_stall_when_moving():
    samples = [(0.5 * i, 0.2 * i, 0.0) for i in range(21)]   # 0.2 m/s 匀速
    active = [(0.0, 10.0)]
    assert em.stall_incidents(samples, active, window=3.0, min_progress=0.05) == []


def test_no_stall_when_inactive():
    # 原地不动但没发速度指令（正常停车）→ 不算停滞
    samples = [(0.5 * i, 2.0, 3.0) for i in range(21)]
    assert em.stall_incidents(samples, [], window=3.0, min_progress=0.05) == []


def test_summarize_success_rate():
    records = [
        {"task_id": "a", "result": "success", "makespan_s": 10.0,
         "path_efficiency": 0.8, "odom_drift_final": 0.1, "stall_count": 0,
         "straight_m": 5.0, "path_len_gt": 5.0},          # SPL=1.0
        {"task_id": "b", "result": "timeout", "odom_drift_final": 0.2,
         "stall_count": 2, "straight_m": 4.0, "path_len_gt": 9.0},  # SPL=0
        {"task_id": "c", "result": "success", "makespan_s": 20.0,
         "path_efficiency": 0.6, "odom_drift_final": 0.3, "stall_count": 1,
         "straight_m": 6.0, "path_len_gt": 10.0},         # SPL=0.6
    ]
    s = em.summarize(records)
    assert s["n_tasks"] == 3
    assert s["n_success"] == 2
    assert s["success_rate"] == pytest.approx(2 / 3)
    assert s["mean_makespan_s"] == pytest.approx(15.0)   # 只统计成功任务
    assert s["total_stall_incidents"] == 3
    # SPL：失败计 0，成功按 l/max(p,l)（Anderson 2018）
    assert s["spl"] == pytest.approx((1.0 + 0.0 + 0.6) / 3)


def test_spl_edge_cases():
    # 失败任务
    assert em.spl({"result": "timeout", "straight_m": 5, "path_len_gt": 8}) is None
    # 缺字段
    assert em.spl({"result": "success"}) is None
    # 实际路径比直线短（异常数据）→ 分母取 max 保证 ≤1
    assert em.spl({"result": "success", "straight_m": 5.0,
                   "path_len_gt": 4.0}) == pytest.approx(1.0)


def test_load_tasks_roundtrip(tmp_path):
    p = tmp_path / "t.yaml"
    p.write_text("""
tasks:
  run_id: unit_run
  items:
    - id: g1
      pose: [1.0, 2.0, 0.5]
""", encoding="utf-8")
    spec = em.load_tasks(str(p))
    assert spec["run_id"] == "unit_run"
    assert spec["goal_frame"] == "map"
    assert spec["goal_tolerance"] == 0.15
    assert spec["default_timeout"] == 180.0
    assert spec["items"][0]["pose"] == [1.0, 2.0, 0.5]


def test_load_tasks_rejects_bad_pose(tmp_path):
    p = tmp_path / "bad.yaml"
    p.write_text("""
tasks:
  run_id: bad
  items:
    - id: g1
      pose: [1.0, 2.0]
""", encoding="utf-8")
    with pytest.raises(ValueError):
        em.load_tasks(str(p))


def test_shipped_task_set_valid():
    import pathlib
    tasks_dir = pathlib.Path(__file__).resolve().parents[1] / "tasks"
    spec = em.load_tasks(str(tasks_dir / "patrol_a.yaml"))
    assert spec["run_id"] == "patrol_a_001"
    assert len(spec["items"]) == 4
    # 目标必须落在房间内部（laboratory.sdf 界内）
    for it in spec["items"]:
        x, y = it["pose"][0], it["pose"][1]
        assert 1.5 < x < 11.0, it
        assert 0.4 < y < 5.2, it
