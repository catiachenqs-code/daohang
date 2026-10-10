#!/usr/bin/env python3
"""Evaluation runner: 一次实验 = 一组导航任务，自动采集指标并落盘。

与 scenario_runner / change_event_logger 同一套运行方式与产物风格：
  ros2 run ranger_mini_v3_navigation eval_runner \
      --ros-args -p task_file:=<任务集YAML> [-p output_dir:=...]

依赖（均已在上游仿真中存在，无需改上游的包）：
  /ground_truth/odom  —— 真值位姿（评测基准）
  /odom               —— 轮式里程计（漂移指标）
  /amcl_pose          —— 定位位姿（误差指标；没有 AMCL 时自动跳过）
  /cmd_vel            —— 速度指令（停滞检测的"活跃"判据）
  navigate_to_pose    —— Nav2 动作（ranger_mini_v3_nav2 包负责启动）

产物（output_dir 下）：
  <UTC时间戳>_<run_id>.jsonl        每任务一行完整指标
  <UTC时间戳>_<run_id>.summary.yaml 汇总（SR/耗时/效率/漂移/停滞）

所有时间均用仿真时间（/clock），real factor 慢不影响指标口径。
"""
import hashlib
import json
import math
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

from . import eval_metrics as em


def _code_version():
    """数据溯源：正在运行的源文件内容哈希 + 所在 git 仓库描述。

    WSL 里实际加载的是 install/ 拷贝（改主本不重建不生效，2026-10-10 踩坑），
    所以哈希必须算运行时文件本身——它是"这份数据由哪版代码产出"的最终事实。
    """
    try:
        sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:12]
    except OSError:
        sha = "unknown"
    git = ""
    for repo in (Path.cwd(), Path("/mnt/d/导航"), Path("D:/导航"),
                 Path(__file__).resolve().parents[2]):
        try:
            out = subprocess.run(
                ["git", "-C", str(repo), "describe", "--always", "--dirty"],
                capture_output=True, text=True, timeout=5)
            if out.returncode == 0:
                git = out.stdout.strip()
                break
        except (OSError, subprocess.TimeoutExpired):
            pass
    return {"sha256_12": sha, "file": str(Path(__file__)), "git": git}


def _xy(msg):
    """Odometry / PoseWithCovarianceStamped → (x, y)。"""
    p = msg.pose.pose
    return p.position.x, p.position.y


class EvalRunner(Node):

    def __init__(self):
        super().__init__("eval_runner")
        self.declare_parameter("task_file", "")
        self.declare_parameter("output_dir",
                               str(Path.home() / "ranger_nav_change_logs"))
        task_file = self.get_parameter("task_file").value
        if not task_file:
            self.get_logger().fatal("task_file 参数必填（任务集 YAML 路径）")
            raise SystemExit(2)
        try:
            self.spec = em.load_tasks(task_file)
        except (OSError, ValueError) as e:
            self.get_logger().fatal(f"任务集加载/校验失败: {e}")
            raise SystemExit(2)

        self.output_dir = Path(self.get_parameter("output_dir").value).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        run_id = self.spec["run_id"]
        self.jsonl_path = self.output_dir / f"{stamp}_{run_id}.jsonl"

        # ---- 采样缓存（每个任务开始时清空） ----
        self._sim_now = None
        self.gt = []          # [(t, x, y)]  ground truth
        self.odom = []        # [(t, x, y)]  wheel odometry
        self.amcl = []        # [(t, x, y)]  localization (optional)
        self.cmd_active = []  # [(t0, t1)]   cmd_vel 活跃区间
        self._cmd_on = False
        self._cmd_t0 = None

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self._on_gt, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)

        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.get_logger().info(
            f"评测任务集 {run_id}: {len(self.spec['items'])} 个目标, "
            f"goal_tolerance={self.spec['goal_tolerance']}m, "
            f"默认超时 {self.spec['default_timeout']}s (sim)")

    # ------------------------------------------------------------ callbacks
    def _on_clock(self, msg):
        self._sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _now(self):
        return self._sim_now if self._sim_now is not None else 0.0

    def _on_gt(self, msg):
        x, y = _xy(msg)
        self.gt.append((self._stamp(msg), x, y))

    def _on_odom(self, msg):
        x, y = _xy(msg)
        self.odom.append((self._stamp(msg), x, y))

    def _on_amcl(self, msg):
        x, y = _xy(msg)
        self.amcl.append((self._stamp(msg), x, y))

    def _stamp(self, msg):
        """消息头时间戳（仿真时间）；头为空时退回当前 /clock。"""
        h = msg.header.stamp
        t = h.sec + h.nanosec * 1e-9
        return t if t > 0 else self._now()

    def _on_cmd(self, msg):
        active = abs(msg.linear.x) + abs(msg.angular.z) > 1e-3
        t = self._now()
        if active and not self._cmd_on:
            self._cmd_on, self._cmd_t0 = True, t
        elif not active and self._cmd_on:
            self._cmd_on = False
            self.cmd_active.append((self._cmd_t0, t))

    def _close_cmd(self):
        if self._cmd_on:
            self._cmd_on = False
            self.cmd_active.append((self._cmd_t0, self._now()))

    # ------------------------------------------------------------ per-task
    def _reset_buffers(self):
        self.gt, self.odom, self.amcl = [], [], []
        self.cmd_active = []
        self._cmd_on, self._cmd_t0 = False, None

    def _goal_msg(self, item):
        x, y, yaw = (float(v) for v in item["pose"])
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.spec["goal_frame"]
        goal.pose.header.stamp.sec = int(self._now())
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def _spin_until(self, predicate, timeout_sim):
        t0 = self._now()
        while not predicate():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._sim_now is not None and self._now() - t0 > timeout_sim:
                return False
            if self._sim_now is None:
                # /clock 未就绪：用墙钟兜底防止死等
                if time.monotonic() - getattr(self, "_wall_t0", 0) > 30.0:
                    return False
        return True

    def _spin_until_wall(self, predicate, timeout_wall):
        """墙钟版等待：用于目标接受握手（控制面）。

        仿真时钟在空载时会加速（RTF 突发），用仿真秒当窗口会被瞬间烧穿，
        造成首目标误判 goal_reject；只有导航过程计时（数据面）才用仿真钟。
        """
        t0 = time.monotonic()
        while not predicate():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.monotonic() - t0 > timeout_wall:
                return False
        return True

    def _send_goal(self, item):
        """发目标并等接受；首目标遇冷启动拒绝/超时则重试一次。"""
        for attempt in (1, 2):
            future = self.client.send_goal_async(self._goal_msg(item))
            ok = self._spin_until_wall(lambda: future.done(), 30.0)
            if ok and future.done() and future.result().accepted:
                return future.result()
            self.get_logger().warning(
                f"目标 {item['id']} 第 {attempt} 次未接受"
                f"（done={future.done()}），"
                + ("5s 后重试" if attempt == 1 else "放弃"))
            time.sleep(5.0)
        return None

    def _run_task(self, item):
        timeout = float(item.get("timeout", self.spec["default_timeout"]))
        gx, gy = float(item["pose"][0]), float(item["pose"][1])
        self._reset_buffers()
        self._wall_t0 = time.monotonic()

        if not self.client.wait_for_server(timeout_sec=10.0):
            return {"task_id": item["id"], "result": "no_action_server"}

        send_t = self._now()
        handle = self._send_goal(item)
        if handle is None:
            return {"task_id": item["id"], "result": "goal_reject"}
        result_future = handle.get_result_async()

        done = self._spin_until(lambda: result_future.done(), timeout)
        self._close_cmd()
        end_t = self._now()

        rec = {
            "task_id": item["id"],
            "goal": [gx, gy],
            "timeout_s": timeout,
            "t_start": send_t,
            "t_end": end_t,
        }
        if not done:
            handle.cancel_goal_async()
            rec["result"] = "timeout"
        else:
            status = result_future.result().status
            rec["result"] = ("success" if status == GoalStatus.STATUS_SUCCEEDED
                             else f"status_{status}")
        # ---- 指标（真值缺失时逐项降级为 None） ----
        # 效率类只对成功任务有意义：abort 任务走了一半路径，
        # straight/path 是"直线 ÷ 半截路径"，会出 >1 的无意义值（2026-10-10 评审指出）
        success = rec["result"] == "success"
        if self.gt:
            rec["makespan_s"] = end_t - send_t
            rec["path_len_gt"] = em.path_length(self.gt)
            sx, sy = self.gt[0][1], self.gt[0][2]
            straight = em._dist((sx, sy), (gx, gy))
            rec["straight_m"] = straight
            if success and rec["path_len_gt"] and rec["path_len_gt"] > 0:
                rec["path_efficiency"] = straight / rec["path_len_gt"]
            rec["gt_dist_final"] = em._dist((self.gt[-1][1], self.gt[-1][2]),
                                            (gx, gy))
        odom_pairs = em.pair_by_time(self.gt, self.odom)
        s = em.error_stats(odom_pairs)
        if s:
            rec["odom_drift_final"] = s["final"]
            rec["odom_drift_rms"] = s["rms"]
        amcl_pairs = em.pair_by_time(self.gt, self.amcl)
        s = em.error_stats(amcl_pairs)
        if s:
            rec["amcl_err_rms"] = s["rms"]
            rec["amcl_err_final"] = s["final"]
        stalls = em.stall_incidents(self.gt, self.cmd_active)
        rec["stall_count"] = len(stalls)
        rec["stall_windows"] = [[round(a, 2), round(b, 2)] for a, b in stalls]
        return rec

    # ------------------------------------------------------------ main loop
    def run(self):
        records = []
        with open(self.jsonl_path, "a", encoding="utf-8") as fh:
            for item in self.spec["items"]:
                self.get_logger().info(
                    f"TASK {item['id']} -> {item['pose']} (timeout "
                    f"{item.get('timeout', self.spec['default_timeout'])}s)")
                rec = self._run_task(item)
                records.append(rec)
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
                fh.flush()
                self.get_logger().info(
                    f"TASK {item['id']} {rec.get('result')} "
                    f"makespan={rec.get('makespan_s')} "
                    f"drift_final={rec.get('odom_drift_final')}")

        summary = em.summarize(records)
        summary["run_id"] = self.spec["run_id"]
        summary["goal_tolerance"] = self.spec["goal_tolerance"]
        summary["log_file"] = self.jsonl_path.name
        summary["code_version"] = _code_version()
        path = self.output_dir / f"{self.jsonl_path.stem}.summary.yaml"
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(summary, f, allow_unicode=True, sort_keys=False)
        self.get_logger().info(
            f"评测完成: SR={summary['success_rate']} "
            f"({summary['n_success']}/{summary['n_tasks']}) -> {path.name}")


def main(args=None):
    rclpy.init(args=args)
    node = EvalRunner()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
