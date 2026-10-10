"""Pure-Python evaluation metrics (no rclpy) —— Windows/CI 可直接测。

指标定义（与 README 评测协议一致）：
  path_length      里程：相邻样本位移求和；跳变段（>JUMP_M）不计
                   （重定位/话题重启造成的瞬移不是真实运动）。
  error_stats      配对误差序列统计（均值/RMS/最大/末值），用于
                   轮式里程计漂移（odom vs ground_truth）与
                   定位误差（amcl vs ground_truth）。
  stall_incidents  停滞事件：窗口内位移 < min_progress 且 cmd_vel
                   活跃占比 > 0.5 —— 撞上料堆的代理信号（真接触
                   传感器需改上游模型，先不做，见 README 边界）。
  summarize        任务级汇总：SR、平均耗时、平均路径效率等。
"""
import bisect
import math
from pathlib import Path

import yaml

# 相邻两帧位移超过此值视为跳变（重定位/录制重启），不计入里程
JUMP_M = 0.5


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


# ------------------------------------------------------------------ 里程
def path_length(samples, jump=JUMP_M):
    """samples: [(t, x, y), ...]（按时间升序）→ 里程（米）。"""
    total = 0.0
    prev = None
    for _, x, y in samples:
        cur = (x, y)
        if prev is not None and _dist(prev, cur) <= jump:
            total += _dist(prev, cur)
        prev = cur
    return total


# ------------------------------------------------------------------ 配对与误差
def pair_by_time(truth, est, max_dt=0.1):
    """按 est 时刻在 truth 里找最近邻（|dt|<=max_dt）配对。

    truth/est: [(t, x, y), ...]；返回 [(truth_xy, est_xy), ...]。
    无配对的 est 样本丢弃（两话题频率不同，正常）。
    """
    ts = [s[0] for s in truth]
    pairs = []
    for t, x, y in est:
        i = bisect.bisect_left(ts, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(truth):
                d = abs(truth[j][0] - t)
                if d <= max_dt and (best is None or d < best[0]):
                    best = (d, truth[j])
        if best is not None:
            pairs.append(((best[1][1], best[1][2]), (x, y)))
    return pairs


def error_stats(pairs):
    """配对误差（米）统计。返回 None 表示无样本。"""
    if not pairs:
        return None
    errs = [_dist(a, b) for a, b in pairs]
    n = len(errs)
    return {
        "mean": sum(errs) / n,
        "rms": math.sqrt(sum(e * e for e in errs) / n),
        "max": max(errs),
        "final": errs[-1],
        "n": n,
    }


# ------------------------------------------------------------------ 停滞
def overlap_fraction(active, a, b):
    """活跃区间列表 active=[(s,e)] 与窗口 [a,b] 的时间重叠占比。"""
    span = b - a
    if span <= 0 or not active:
        return 0.0
    total = sum(max(0.0, min(e, b) - max(s, a)) for s, e in active)
    return min(1.0, total / span)


def stall_incidents(samples, active, window=3.0, min_progress=0.05):
    """停滞事件检测。samples=[(t,x,y)]，active=[(t0,t1)] cmd_vel 活跃区间。

    滑窗（步长 window/2）：位移 < min_progress 且活跃占比 > 0.5 → 候选；
    相邻候选合并为一个事件。返回 [(t_start, t_end), ...]（仿真秒）。
    """
    if len(samples) < 2:
        return []
    incidents = []
    t = samples[0][0] + window
    t_end = samples[-1][0]
    while t <= t_end:
        seg = [s for s in samples if t - window <= s[0] <= t]
        if len(seg) >= 2:
            prog = _dist((seg[0][1], seg[0][2]), (seg[-1][1], seg[-1][2]))
            if prog < min_progress and overlap_fraction(active, t - window, t) > 0.5:
                if incidents and t - incidents[-1][1] <= window:
                    incidents[-1] = (incidents[-1][0], t)
                else:
                    incidents.append((t - window, t))
        t += window / 2.0
    return incidents


# ------------------------------------------------------------------ 汇总
def _mean(vals):
    vals = [v for v in vals if v is not None]
    return sum(vals) / len(vals) if vals else None


def spl(record):
    """单任务 SPL（Anderson 2018）：S · l / max(p, l)。

    l = 起点到目标的最短路——此处用直线距离作代理（无理想路径信息时的
    标准近似，开题协议页需注明）；p = 实际里程（真值轨迹）。
    失败任务 SPL=0（由 summarize 处理）。
    """
    l = record.get("straight_m")
    p = record.get("path_len_gt")
    if not l or not p or record.get("result") != "success":
        return None
    return l / max(p, l)


def summarize(records):
    """任务记录列表 → 实验汇总（写 summary.yaml 用）。

    单条记录字段（eval_runner 产出）：task_id, result, makespan_s,
    path_len_gt, straight_m, path_efficiency, odom_drift_final,
    amcl_err_rms, stall_count, ...
    """
    n = len(records)
    succ = [r for r in records if r.get("result") == "success"]
    # SPL：成功任务按各自 l/max(p,l)，失败任务计 0（Anderson 口径）
    spls = [(spl(r) if spl(r) is not None else 0.0) for r in records]
    return {
        "n_tasks": n,
        "n_success": len(succ),
        "success_rate": (len(succ) / n) if n else None,
        "spl": (sum(spls) / n) if n else None,
        "mean_makespan_s": _mean([r.get("makespan_s") for r in succ]),
        "mean_path_efficiency": _mean([r.get("path_efficiency") for r in succ]),
        "mean_odom_drift_final": _mean([r.get("odom_drift_final") for r in records]),
        "mean_amcl_err_rms": _mean([r.get("amcl_err_rms") for r in records]),
        "total_stall_incidents": sum(r.get("stall_count", 0) for r in records),
        "results": {r.get("task_id", "?"): r.get("result", "?") for r in records},
    }


# ------------------------------------------------------------------ 任务集
def load_tasks(path):
    """加载并校验导航任务集 YAML，返回规范化 spec（eval_runner 用）。

    格式：
      tasks:
        run_id: patrol_a_001
        goal_frame: map          # 默认 map
        goal_tolerance: 0.15     # m，默认 0.15
        default_timeout: 180.0   # 仿真秒
        items:
          - id: g1
            pose: [x, y, yaw]
            timeout: 120.0       # 可选，覆盖默认
    """
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or not isinstance(data.get("tasks"), dict):
        raise ValueError(f"task file must be a mapping with 'tasks': {path}")
    spec = data["tasks"]
    spec.setdefault("run_id", Path(path).stem)
    spec.setdefault("goal_frame", "map")
    spec.setdefault("goal_tolerance", 0.15)
    spec.setdefault("default_timeout", 180.0)

    items = spec.get("items")
    if not isinstance(items, list) or not items:
        raise ValueError("'items' must be a non-empty list")
    errors = []
    for i, it in enumerate(items):
        where = f"items[{i}]"
        if not isinstance(it, dict) or "id" not in it:
            errors.append(f"{where}: missing 'id'")
            continue
        pose = it.get("pose")
        if not (isinstance(pose, list) and len(pose) == 3):
            errors.append(f"{where}: 'pose' must be [x, y, yaw]")
        else:
            try:
                [float(v) for v in pose]
            except (TypeError, ValueError):
                errors.append(f"{where}: 'pose' entries must be numbers")
        if "timeout" in it:
            try:
                if float(it["timeout"]) <= 0:
                    errors.append(f"{where}: 'timeout' must be > 0")
            except (TypeError, ValueError):
                errors.append(f"{where}: 'timeout' must be a number")
    if errors:
        raise ValueError("task file validation failed:\n  - " + "\n  - ".join(errors))
    return spec
