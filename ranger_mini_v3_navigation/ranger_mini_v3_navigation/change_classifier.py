"""空间相关性分档器：变化事件 → 空间关系分类 → 策略选择（纯逻辑，可单测）。

分类依据（2026-10-13 A/B 实验的三条件结论）：
  - block_path    ：事件挡在某任务路径上，但有替代路线 → 补标记（costmap patch）
  - block_corridor：事件挡在唯一通路上（门洞），补标记会封路 → 抑制标记
  - off_path      ：事件不影响任何任务路径 → 不标记（清除同名旧补丁）

策略映射：
  block_path    → costmap 标记（ObstacleLayer patch）
  block_corridor → 抑制：不标记，也不降速（降速是另一个 semantic_slow 臂）
  off_path      → 不标记

原型用直线路径近似（与 analyze_matrix.py 同口径）；
v2 升级为静态图上的 A* 全局规划器回放（更准，但需要 nav_msgs/OccupancyGrid）。
"""
import math


def dist_seg(p, a, b):
    """点 p 到线段 ab 的距离。"""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class ChangeClassifier:
    """变化事件语义分档器。

    参数：
      patrol      : 巡逻航点序列 [(x, y), ...]，含出生点和全部目标
      door_gaps   : 已知窄通道 [(x, y, half_width), ...]，如门洞 (5.7, 3.4, 1.0)
      block_r     : 路径阻挡判定半径（默认 0.9m = 料堆半宽 + 车半宽 + 余量）
      corridor_r  : 窄通道判定半径（默认 = door_gap 的 half_width）
    """

    def __init__(self, patrol, door_gaps=None,
                 block_r=0.9, corridor_r=None):
        self.patrol = patrol
        self.door_gaps = door_gaps or []
        self.block_r = block_r
        self.corridor_r = corridor_r

    def _path_segments(self):
        """巡逻路径的连续线段列表。"""
        return [(self.patrol[i], self.patrol[i + 1])
                for i in range(len(self.patrol) - 1)]

    def _in_corridor(self, x, y):
        """事件是否在窄通道内（门洞等唯一通路）。"""
        for cx, cy, hw in self.door_gaps:
            if math.hypot(x - cx, y - cy) <= hw:
                return True
        return False

    def _blocked_task_ids(self, x, y):
        """事件挡住了哪些任务的路径段（按任务段索引返回）。"""
        blocked = []
        for i, (a, b) in enumerate(self._path_segments()):
            if dist_seg((x, y), a, b) < self.block_r:
                blocked.append(i)  # 段 i 连接 patrol[i] → patrol[i+1]
        return blocked

    def classify(self, event):
        """变化事件 → (category, confidence, affected_segment_ids, strategy)。

        event: dict，至少含 action / pose / tag。
        返回：
          category    : "block_path" | "block_corridor" | "off_path"
          confidence  : 0.0~1.0
          segments    : 受影响的路径段索引列表
          strategy    : "patch" | "suppress" | "ignore"
        """
        tag = event.get("tag", "material_pile")
        action = event.get("action", "")
        pose = event.get("pose") or [0.0, 0.0]
        x, y = float(pose[0]), float(pose[1])

        # delete 不产生新障碍（空间反而变大）→ 永远 ignore
        if action == "delete":
            return ("off_path", 0.95, [], "ignore")

        # 结构类事件不动（语义白名单）
        if tag != "material_pile":
            return ("off_path", 0.9, [], "ignore")

        # 窄通道判定优先（门洞被封 = 唯一通路被堵）
        if self._in_corridor(x, y):
            segs = self._blocked_task_ids(x, y)
            return ("block_corridor", 0.85, segs, "suppress")

        # 路径阻挡判定
        segs = self._blocked_task_ids(x, y)
        if segs:
            return ("block_path", 0.80, segs, "patch")

        return ("off_path", 0.75, [], "ignore")


def make_classifier(task_goals, door_gaps=None, spawn=(2.3, 2.4)):
    """工厂：从任务目标列表构造分类器（自动加出生点为路径起点）。

    spawn 默认是上游仿真的出生点；实车换场地时由 patcher 的
    spawn_point 参数传入实车出发位（起点错 → 路径段错 → block_path 误判）。
    """
    patrol = [tuple(spawn)] + [(float(g[0]), float(g[1])) for g in task_goals]
    return ChangeClassifier(patrol, door_gaps=door_gaps)
