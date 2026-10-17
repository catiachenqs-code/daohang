"""轻档补丁的纯逻辑层：事件状态机 + 标记点云几何（无 ROS 依赖，可单测）。

2026-10-17 修订（review fix）：
  旧版 ``PileTracker`` 只做“事件 -> 活跃料堆表”，补丁节点在
  ``off_path`` / ``delete`` / ``block_corridor`` 分支里提前 return，状态机
  根本看不到这些事件，于是：
    - 已删除的料堆永远留在表里，2Hz 继续发幽灵补丁；
    - 从路径上挪到路径外的料堆，旧位置的补丁永远不撤销；
    - 被判为 corridor 的料堆如果之前标过，也不会被清掉。
  新状态机把“是否补丁”变成状态的一部分：``off_path`` / ``block_corridor``
  是**清除**语义，不是“忽略事件”；delete 也是清除。这样补丁集合始终等于
  “当前仍在路径上、且不是唯一通路的事件集合”。

状态返回值统一为 ``(name, status, changed)``：
  status ∈ spawn | move | delete | cleared_off_path | cleared_corridor |
           ignored_tag | ignored_schema | ignored_action
"""
import math


class PatchState:
    """事件流 + 语义分类 -> 当前应发布补丁的料堆表。

    参数：
      enabled_tags : 允许进入补丁层的语义标签；其他标签的事件会把同名料堆
                     从表中清除（结构不动 = 语义白名单）。

    ``piles`` 的每个值：``{"x", "y", "tag", "patch"}``；``patch=False`` 的条目
    只是历史/调试用途，不会进入点云。
    """

    def __init__(self, enabled_tags=("material_pile",)):
        self.enabled_tags = tuple(enabled_tags)
        self.piles = {}   # name -> dict(x, y, tag, patch)

    def apply(self, ev, category=None):
        """把事件并入状态。

        category=None 表示“不做语义判断”（旧测试/纯跟踪用法），按补丁处理；
        category ∈ {"block_path", "off_path", "block_corridor"} 表示分类器结论。
        返回 (name, status, changed)。
        """
        tag = ev.get("tag", "material_pile")
        name = ev.get("name")
        action = ev.get("action")
        pose = ev.get("pose") or [0.0, 0.0]

        if not name or not action:
            return None, "ignored_schema", False

        if action == "delete":
            existed = self.piles.pop(name, None) is not None
            return name, "delete", existed

        if action not in ("spawn", "move"):
            return None, "ignored_action", False

        # 结构类（或任何非白名单标签）：不应有补丁；同名旧补丁要撤掉。
        if tag not in self.enabled_tags:
            existed = self.piles.pop(name, None) is not None
            return name, "ignored_tag", existed

        # off_path / block_corridor 是“清除”而不是“忽略”：
        # 事件描述的是对象的新位置，旧位置的点必须撤销。
        if category in ("off_path", "block_corridor"):
            existed = self.piles.pop(name, None) is not None
            return name, f"cleared_{category}", existed

        # block_path，或 category=None 的纯跟踪模式：标记。
        self.piles[name] = {
            "x": float(pose[0]),
            "y": float(pose[1]),
            "tag": tag,
            "patch": True,
        }
        return name, action, True

    @property
    def active(self):
        """当前参与补丁的料堆数。"""
        return sum(1 for p in self.piles.values() if p.get("patch", True))


# 兼容旧名字与旧调用：PileTracker 就是 PatchState。
PileTracker = PatchState


def pile_cloud_points(piles, radius, ring_points, z):
    """活跃料堆表 -> 标记点云坐标列表（每堆：圆环 + 圆心）。

    只输出 ``patch`` 不为 False 的条目；旧测试里手工构造的 dict 没有该键，
    默认视为参与补丁。
    """
    pts = []
    for p in piles.values():
        if p.get("patch", True) is False:
            continue
        pts.append((p["x"], p["y"], z))
        for i in range(ring_points):
            a = 2.0 * math.pi * i / ring_points
            pts.append((p["x"] + radius * math.cos(a),
                        p["y"] + radius * math.sin(a), z))
    return pts
