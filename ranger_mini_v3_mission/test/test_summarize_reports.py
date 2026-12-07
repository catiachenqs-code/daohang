"""``scripts/summarize_mission_reports.py`` 的汇总口径测试。

脚本用 importlib 按路径加载，避免把 scripts/ 变成包；数字全部手算核对。
"""
import importlib.util
import json
import os

import pytest

# scripts/ 不属于任何 ROS 包，wsl_build_new_pkgs.sh 只把包目录拷进 $WS/src，
# 因此 $WS/src/scripts 通常不存在。按以下顺序找脚本，最后回退到仓库主本。
_CANDIDATES = [
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "scripts")),
    os.environ.get("MISSION_SCRIPTS_DIR", ""),
    "/mnt/d/导航/scripts",
]
_SCRIPT_NAME = "summarize_mission_reports.py"
SCRIPT = next(
    (os.path.join(c, _SCRIPT_NAME) for c in _CANDIDATES
     if c and os.path.exists(os.path.join(c, _SCRIPT_NAME))),
    os.path.join(_CANDIDATES[0], _SCRIPT_NAME),
)


def _load_module():
    if not os.path.exists(SCRIPT):
        # 必须带 allow_module_level：模块级 skip 不带该参数时，pytest 会把这个
        # Skipped 抛出收集阶段，导致同批次其余测试文件一条都不收集（静默 0 用例）。
        pytest.skip("找不到汇总脚本：%s" % SCRIPT, allow_module_level=True)
    spec = importlib.util.spec_from_file_location("summarize_reports", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


summ = _load_module()


def _entry(success, truth_pos=None, truth_yaw=None, failure_name=None):
    return {
        "station_id": 1,
        "success": success,
        "failure_reason": 0 if success else 3,
        "failure_name": failure_name or ("FAIL_NONE" if success else
                                         "FAIL_OUT_OF_TOLERANCE"),
        "anchor_err_pos": 0.0,
        "anchor_err_yaw": 0.0,
        "truth_anchor_err_pos": truth_pos,
        "truth_anchor_err_yaw": truth_yaw,
    }


def _write(directory, name, report):
    path = os.path.join(directory, name)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(report, handle, ensure_ascii=False)
    return path


@pytest.fixture
def reports_dir(tmp_path):
    """2 份报告、5 站、4 成功；真值样本 4 个位置 + 4 个朝向。"""
    _write(tmp_path, "mission_report_a.json", {
        "map_id": "lab", "completed": False, "stations_planned": 3,
        "stations_succeeded": 2, "total_duration_s": 12.5,
        "abort_reason": "station_failed:2", "results": [
            _entry(True, 0.02, 0.01),
            _entry(True, 0.04, 0.03),
            _entry(False, None, None),
        ]})
    _write(tmp_path, "mission_report_b.json", {
        "map_id": "lab", "completed": True, "stations_planned": 2,
        "stations_succeeded": 2, "total_duration_s": 7.25,
        "abort_reason": "", "results": [
            _entry(True, 0.06, 0.02),
            _entry(True, 0.08, 0.04),
        ]})
    return tmp_path


def test_counts_and_success_rate(reports_dir):
    reports, skipped = summ.load_reports(str(reports_dir))
    assert skipped == []
    stats = summ.summarize(reports)
    assert stats["reports"] == 2
    assert stats["stations"] == 5
    assert stats["stations_succeeded"] == 4
    assert stats["stations_planned"] == 5
    assert stats["success_rate"] == pytest.approx(0.8)


def test_truth_error_stats_match_hand_calculation(reports_dir):
    """位置 0.02/0.04/0.06/0.08 -> 均值 0.05，p95 = 0.077；
    朝向 0.01/0.02/0.03/0.04 -> 均值 0.025，p95 = 0.0385。"""
    reports, _ = summ.load_reports(str(reports_dir))
    stats = summ.summarize(reports)
    assert stats["truth_pos"]["count"] == 4
    assert stats["truth_pos"]["mean"] == pytest.approx(0.05)
    assert stats["truth_pos"]["p95"] == pytest.approx(0.077)
    assert stats["truth_yaw"]["count"] == 4
    assert stats["truth_yaw"]["mean"] == pytest.approx(0.025)
    assert stats["truth_yaw"]["p95"] == pytest.approx(0.0385)


def test_failure_reason_counts(reports_dir):
    reports, _ = summ.load_reports(str(reports_dir))
    stats = summ.summarize(reports)
    assert stats["failure_counts"] == {"FAIL_OUT_OF_TOLERANCE": 1}


def test_per_report_rows(reports_dir):
    reports, _ = summ.load_reports(str(reports_dir))
    stats = summ.summarize(reports)
    rows = {row["file"]: row for row in stats["per_report"]}
    assert rows["mission_report_a.json"]["stations"] == 3
    assert rows["mission_report_a.json"]["succeeded"] == 2
    assert rows["mission_report_a.json"]["completed"] is False
    assert rows["mission_report_a.json"]["abort_reason"] == "station_failed:2"
    assert rows["mission_report_b.json"]["duration_s"] == pytest.approx(7.25)


def test_markdown_contains_tables(reports_dir):
    reports, skipped = summ.load_reports(str(reports_dir))
    text = summ.render_markdown(summ.summarize(reports), skipped)
    assert "成功率 80.0%" in text
    assert "| 位置误差（m） | 4 | 0.0500 | 0.0770 |" in text
    assert "| `FAIL_OUT_OF_TOLERANCE` | 1 |" in text
    assert "mission_report_b.json" in text


def test_empty_directory_does_not_crash(tmp_path):
    reports, skipped = summ.load_reports(str(tmp_path))
    assert reports == [] and skipped == []
    stats = summ.summarize(reports)
    assert stats["reports"] == 0
    assert stats["success_rate"] is None
    assert stats["truth_pos"]["mean"] is None
    text = summ.render_markdown(stats, skipped)
    assert "没有可用的任务报告" in text
    assert "mission_reports" in text


def test_missing_truth_fields_counted_as_no_sample(tmp_path):
    """全部缺 truth 字段：不崩，样本数 0，表里给提示。"""
    _write(tmp_path, "r.json", {
        "map_id": "lab", "completed": True, "stations_planned": 1,
        "stations_succeeded": 1, "total_duration_s": 1.0, "results": [
            {"success": True},
        ]})
    reports, _ = summ.load_reports(str(tmp_path))
    stats = summ.summarize(reports)
    assert stats["stations"] == 1
    assert stats["truth_pos"]["count"] == 0
    assert stats["truth_pos"]["mean"] is None
    assert stats["truth_pos"]["p95"] is None
    text = summ.render_markdown(stats, [])
    assert "没有可用的 `truth_anchor_err_*` 样本" in text


def test_broken_json_is_skipped_with_reason(tmp_path):
    _write(tmp_path, "good.json", {
        "map_id": "lab", "completed": True, "stations_planned": 1,
        "stations_succeeded": 1, "results": [{"success": True}]})
    with open(os.path.join(tmp_path, "bad.json"), "w", encoding="utf-8") as f:
        f.write("{not json")
    with open(os.path.join(tmp_path, "shape.json"), "w", encoding="utf-8") as f:
        json.dump({"map_id": "x"}, f)

    reports, skipped = summ.load_reports(str(tmp_path))
    assert len(reports) == 1
    reasons = dict(skipped)
    assert "解析失败" in reasons["bad.json"]
    assert "results" in reasons["shape.json"]


def test_percentile_matches_numpy():
    np = pytest.importorskip("numpy")
    data = [0.31, 0.02, 0.77, 0.45, 0.11, 0.93, 0.58]
    for pct in (0.0, 5.0, 50.0, 95.0, 100.0):
        assert summ.percentile(data, pct) == pytest.approx(
            float(np.percentile(data, pct)), abs=1e-12)


def test_percentile_edge_cases():
    assert summ.percentile([], 95.0) is None
    assert summ.percentile([0.3], 95.0) == pytest.approx(0.3)


def test_cli_writes_markdown_and_json(reports_dir, tmp_path):
    md = tmp_path / "out" / "summary.md"
    js = tmp_path / "out" / "summary.json"
    code = summ.main([str(reports_dir), "--out", str(md), "--json", str(js)])
    assert code == 0
    assert md.exists() and js.exists()
    payload = json.loads(js.read_text(encoding="utf-8"))
    assert payload["stats"]["stations"] == 5
    assert "任务报告汇总" in md.read_text(encoding="utf-8")


def test_cli_missing_directory(tmp_path):
    missing = tmp_path / "nope"
    assert summ.main([str(missing)]) == 2
