#!/usr/bin/env python3
"""Scenario runner: 在 laboratory 世界里按剧本注入环境变化。

设计要点（对接 ranger_mini_v3_gazebo，不修改上游的包）：
  - spawn  : `ros2 run ros_gz_sim create ...`——与上游 launch 生成机器人完全同一条
             已验证路径（见 ranger_mini_v3_gazebo/launch/laboratory_sim.launch.py）。
  - delete : `ign service -s /world/<w>/delete_entity ...`（Fortress 二进制为 ign，
             Garden+ 为 gz，自动探测）——直调 Gazebo 服务，绕开 ROS 桥接版本坑。
  - move   : 内部实现为 delete + spawn 复合，不依赖 set_pose 服务。
  - 时间基准: /clock 仿真时间——仿真 real factor 慢时事件仍按剧本的仿真时刻触发。

用法：
  ros2 run ranger_mini_v3_navigation scenario_runner \
      --ros-args -p scenario_file:=<yaml> [-p dry_run:=true]

事件结果通过 std_msgs/String(JSON) 发布到 /navigation/change_event，
由 change_event_logger 落盘为数据集标注。
"""
import os
import shutil
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from . import scenario_utils as su


def _gz_service_binary():
    """Fortress 用 ign，Garden 之后用 gz；返回 None 表示两者都没有。"""
    for b in ("ign", "gz"):
        if shutil.which(b):
            return b
    return None


class ScenarioRunner(Node):

    def __init__(self):
        super().__init__("scenario_runner")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("world", su.DEFAULT_WORLD)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("event_topic", "/navigation/change_event")
        self.declare_parameter("cli_timeout", 60.0)
        # Fortress 的删除服务是 /world/<w>/remove；Garden+ 改名后经此参数调整
        self.declare_parameter("delete_service", "remove")

        scenario_file = self.get_parameter("scenario_file").value
        self.world = self.get_parameter("world").value
        dry = self.get_parameter("dry_run").value
        # launch 传入的是字符串 "true"/"false"，必须显式归一化
        self.dry_run = str(dry).lower() in ("true", "1", "yes") if isinstance(dry, str) else bool(dry)
        timeout = self.get_parameter("cli_timeout").value
        self.cli_timeout = float(timeout)

        if not scenario_file:
            self.get_logger().fatal("scenario_file 参数必填（剧本 YAML 路径）")
            raise SystemExit(2)
        try:
            self.meta, self.events = su.load_scenario(scenario_file)
        except (OSError, ValueError) as e:
            self.get_logger().fatal(f"剧本加载/校验失败: {e}")
            raise SystemExit(2)

        self.models_dir = su.find_models_dir()
        if self.models_dir:
            self.get_logger().info(f"models 目录: {self.models_dir}")
        else:
            self.get_logger().warning(
                "未找到 ranger_mini_v3_gazebo/models（ament 与源码兜底均失败），"
                "spawn 将无法解析 mesh，请设置 GZ_SIM_RESOURCE_PATH")

        self.gz_bin = _gz_service_binary()
        if self.gz_bin is None:
            self.get_logger().warning(
                "未找到 ign/gz 命令，delete/move 动作将失败（spawn 不受影响）")

        self.pub = self.create_publisher(
            String, self.get_parameter("event_topic").value, 10)
        self._clock_sub = self.create_subscription(
            Clock, "/clock", self._on_clock, 10)

        self._now = None
        self._t0 = None          # 剧本 t=0 的锚点（首个 /clock 样本）
        self._seq = 0
        self._ok = 0
        self._idx = 0
        self._last_done_t = None
        self._finished = False

        # 等 logger 等订阅者就绪（最多 5s），避免首个事件发出去没人收
        for _ in range(50):
            if self.pub.get_subscription_count() > 0:
                break
            time.sleep(0.1)
        self._create_timer()

        self.get_logger().info(
            f"剧本 {self.meta['id']}: {len(self.events)} 个事件, "
            f"world={self.world}, hold_after_last={self.meta['hold_after_last']}s (sim)")

        if self.dry_run:
            self._print_plan()
            self.get_logger().info("dry_run：只校验与打印，不执行。")
            rclpy.shutdown()
            sys.exit(0)

    # ------------------------------------------------------------------ clock
    def _create_timer(self):
        self._timer = self.create_timer(0.5, self._tick)  # wall timer, 仅调度用

    def _on_clock(self, msg):
        self._now = msg.clock.sec + msg.clock.nanosec * 1e-9
        # 剧本里的 t 是相对时刻：以本节点收到首个 /clock 的仿真时刻为 t0，
        # 否则对上早已运行的仿真（clock>剧本t）会瞬间补发全部事件。
        if self._t0 is None:
            self._t0 = self._now
            self.get_logger().info(
                f"时间锚点 t0={self._t0:.1f}s，事件按剧本 t + t0 触发")

    # ------------------------------------------------------------------ plan
    def _print_plan(self):
        print(f"scenario: {self.meta['id']}  ({self.meta.get('description','')})")
        print(f"world: {self.world}")
        for ev in self.events:
            pose = ev.get("pose", "-")
            print(f"  t={float(ev['t']):>7.1f}s  {ev['action']:<6} "
                  f"{ev.get('name','-'):<20} pose={pose}")

    # ------------------------------------------------------------------ loop
    def _tick(self):
        if self._finished or self._now is None:
            return
        while self._idx < len(self.events):
            ev = self.events[self._idx]
            if float(ev["t"]) + self._t0 > self._now:
                break
            self._execute(ev)
            self._idx += 1
        if self._idx >= len(self.events):
            self._last_done_t = self._last_done_t or self._now
            if self._now - self._last_done_t >= float(self.meta["hold_after_last"]):
                self._finish()

    def _finish(self):
        self._finished = True
        self.get_logger().info(
            f"剧本执行完毕（成功 {self._ok}/{self._seq}），保持 "
            f"{self.meta['hold_after_last']}s 后退出。")
        self._timer.cancel()
        # 必须显式关停，否则 spin() 永不返回，进程挂着不退出，
        # 无法在实验流水线里顺序跑多个剧本。
        rclpy.shutdown()

    # ------------------------------------------------------------------ exec
    def _publish_event(self, ev):
        msg = String()
        msg.data = su.encode_event(ev)
        self.pub.publish(msg)
        self.get_logger().info(f"EVENT {su.encode_event(ev)}")

    def _execute(self, ev):
        action = ev["action"]
        name = ev.get("name", "")
        model = ev.get("model", su.DEFAULT_MODEL)
        pose = ev.get("pose")
        tag = ev.get("tag", "material_pile")
        self._seq += 1

        if action == "spawn":
            ok, detail = self._do_spawn(name, model, pose)
        elif action == "delete":
            ok, detail = self._do_delete(name)
        elif action == "move":
            ok1, d1 = self._do_delete(name)
            ok2, d2 = self._do_spawn(name, model, pose)
            ok, detail = ok1 and ok2, f"delete:{d1} | spawn:{d2}"
        else:  # validate 已拦截，防御
            ok, detail = False, f"unknown action {action}"

        self._ok = self._ok + (1 if ok else 0)
        rec = su.make_event(self.meta["id"], self._seq, float(ev["t"]),
                            self._now, action, name, model, pose, tag,
                            "ok" if ok else "failed", detail)
        self._publish_event(rec)

    def _spawn_env(self):
        """子进程环境：确保 GZ_SIM_RESOURCE_PATH 含 models 目录（mesh 解析用）。"""
        env = dict(os.environ)
        if self.models_dir:
            existing = env.get("GZ_SIM_RESOURCE_PATH", "")
            paths = [p for p in existing.split(":") if p]
            if self.models_dir not in paths:
                paths.append(self.models_dir)
            env["GZ_SIM_RESOURCE_PATH"] = ":".join(paths)
        return env

    def _do_spawn(self, name, model, pose):
        if not self.models_dir:
            return False, "models dir not found"
        sdf = su.resolve_model_sdf(model, self.models_dir)
        if not sdf:
            return False, f"model.sdf not found for {model}"
        cmd = ["ros2", "run", "ros_gz_sim", "create",
               "-file", sdf,
               "-name", str(name),
               "-allow_renaming", "false",
               "-world", self.world] + su.pose_cli_args(pose)
        try:
            cp = subprocess.run(cmd, capture_output=True, text=True,
                                timeout=self.cli_timeout, env=self._spawn_env())
        except (subprocess.TimeoutExpired, OSError) as e:
            return False, f"{type(e).__name__}: {e}"
        detail = (f"rc={cp.returncode} "
                  f"out={cp.stdout.strip()[:200]} err={cp.stderr.strip()[:200]}")
        return cp.returncode == 0, detail

    def _do_delete(self, name):
        if not self.gz_bin:
            return False, "no ign/gz binary"
        # 实测（Fortress 6.18，2026-10-09）：
        #   1) 服务名是 /world/<w>/remove（delete_entity 是 Garden+ 的名字）；
        #   2) ign CLI 的消息前缀必须用 ignition.msgs.*（gz.msgs.* 别名
        #      构造请求直接报 Unable to create request）。
        prefix = "ignition.msgs" if self.gz_bin == "ign" else "gz.msgs"
        # type: MODEL 必须带：实测（Fortress 6.18）不带时服务返回 data: true
        # 但并不删除（静默假成功），后续同名 spawn 会被改名 _0 造成"复制"假象。
        req = f'name: "{name}" type: MODEL'
        cmd = [self.gz_bin, "service",
               "-s", f"/world/{self.world}/"
                     f"{self.get_parameter('delete_service').value}",
               "--reqtype", f"{prefix}.Entity",
               "--reptype", f"{prefix}.Boolean",
               "--timeout", "3000",
               "--req", req]
        try:
            cp = subprocess.run(cmd, capture_output=True, text=True,
                                timeout=self.cli_timeout)
        except (subprocess.TimeoutExpired, OSError) as e:
            return False, f"{type(e).__name__}: {e}"
        out = (cp.stdout + cp.stderr).strip()
        # ign service 成功响应形如 "data: true"；rc 亦可为 0 而 data: false
        ok = cp.returncode == 0 and "true" in out.lower()
        return ok, f"rc={cp.returncode} out={out[:200]}"


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
