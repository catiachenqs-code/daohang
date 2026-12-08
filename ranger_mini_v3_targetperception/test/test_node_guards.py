"""node.py 结构性回归守卫（不依赖 rclpy，直接核查源码顺序/状态处理）。

覆盖审查项：
1. 低速门控必须拦在 ``_push_cloud_frame()`` 之前，否则停稳后首帧回退
   ``_accumulated_cloud()`` 会把停稳前的高速运动帧混进 1 s 滑窗；
2. 跨目标切换时必须清掉旧目标的 ``_support``（避免新目标静默继承）；
3. ``_rebuild_tracker`` 重建后必须保留里程计位姿并复位 ``_lock_logged``；
4. ``_on_timer`` 对 ``_lock_logged`` / ``lock_frame_info`` 的读写必须在锁内。
"""
import os
import re

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NODE_PY = os.path.join(ROOT, "ranger_mini_v3_targetperception", "node.py")


def _source():
    with open(NODE_PY, "r", encoding="utf-8") as handle:
        return handle.read()


def _method_body(src, name):
    m = re.search(r"\n    def %s\(.*?\n(?=    def |\Z)" % re.escape(name),
                  src, re.S)
    assert m, "未找到方法 %s" % name
    return m.group(0)


def test_low_speed_gate_precedes_cloud_buffer_push():
    body = _method_body(_source(), "_on_cloud")
    gate = body.find("support_speed_ok(")
    push = body.find("self._push_cloud_frame(")
    assert gate != -1, "_on_cloud 缺少低速门控"
    assert push != -1, "_on_cloud 缺少点云入缓冲"
    assert gate < push, "低速门控必须在 _push_cloud_frame() 之前"


def test_prior_switch_clears_stale_support():
    src = _source()
    body = _method_body(src, "_on_prior")
    assert "_support_target_id" in body, "_on_prior 未按 target_id 清理支撑先验"
    assert "self._support = None" in body


def test_support_prior_validates_target_id():
    body = _method_body(_source(), "_on_support_prior")
    assert "_support_target_id" in body
    assert "忽略不匹配的 TargetSupportPrior" in body


def test_rebuild_tracker_keeps_odom_and_resets_lock_log():
    body = _method_body(_source(), "_rebuild_tracker")
    assert "_odom_pose" in body, "重建 tracker 时丢失里程计位姿"
    assert "update_odom(" in body
    assert "_lock_logged = False" in body


def test_timer_lock_logging_inside_lock():
    body = _method_body(_source(), "_on_timer")
    lock_at = body.find("with self._lock:")
    info_at = body.find("lock_frame_info")
    assert lock_at != -1 and info_at != -1
    assert lock_at < info_at, "lock_frame_info 必须在锁内读取"
    # 锁内赋值、锁外打印
    assert body.find("self._lock_logged = True") < body.find(
        "self._locked_pub.publish(")


# ---------------------------------------------------------------------------
# #14 第 1 项：拟合拒收 / partial 帧的节流日志（消灭"零观测零日志"盲查）
# ---------------------------------------------------------------------------
def test_reject_log_param_declared():
    src = _source()
    assert '("reject_log_throttle_s", 2.0)' in src, "缺少拒收日志节流参数"


def test_fit_outcome_logged_before_tracker_update():
    body = _method_body(_source(), "_on_cloud")
    log_at = body.find("self._log_fit_outcome(")
    upd_at = body.find("self._tracker.update_perception(")
    assert log_at != -1, "_on_cloud 未调用 _log_fit_outcome"
    assert upd_at != -1
    assert log_at < upd_at, "拒收日志必须在喂给 tracker 之前打印"


def test_reject_log_reports_reason_and_visible_size():
    body = _method_body(_source(), "_log_fit_outcome")
    assert "拟合拒收" in body
    assert "fit.reason" in body, "拒收日志必须带拒收原因"
    assert "可见点数" in body, "拒收日志必须带可见点数"
    assert "throttle_duration_sec" in body, "拒收日志必须节流"
    assert "_last_reject_reason" in body
    # partial + 完整帧门 的提示（避免把"锁定门饿死"误判成"拟合失败"）
    assert "require_full_frame_for_lock" in body
    assert "partial" in body


def test_silent_early_returns_now_log():
    """先验缺失 / TF 查不到 / 点云为空 原本是静默 return，必须补节流日志。"""
    body = _method_body(_source(), "_on_cloud")
    for phrase in ("尚未收到 TargetPrior", "先验无法变换到", "查不到", "点云为空"):
        assert phrase in body, "缺少静默早退日志: %s" % phrase
