"""占据栅格包装：点/矩形 footprint 碰撞检查与最近障碍距离。

只依赖 numpy，不依赖 nav2_costmap_2d。栅格约定与 nav_msgs/OccupancyGrid
一致：data 按行优先存储（行 = y，列 = x），origin 是格 (0, 0) 左下角
在世界系中的坐标；取值 -1 = 未知，0..100 = 占据概率。

未知格默认按占据处理（保守）。没有栅格时调用方直接传 None，视为全自由，
本模块不提供"全自由栅格"的假实现。

``from_map_yaml`` 直接读 map_server 风格的 ``yaml + pgm``（如
``ranger_mini_v3_nav2/maps/lab.yaml``），不依赖 PyYAML / nav2_map_server：
只解析 map_server 元数据用到的键，pgm 支持 P5（二进制）与 P2（ASCII）。
"""
import math
import os
from dataclasses import dataclass

import numpy as np

from .geometry import Pose2D, normalize_angle


@dataclass
class OccupancyGrid2D:
    """二维占据栅格。

    底盘 footprint 取矩形半长 0.40、半宽 0.35，来自
    ``ranger_mini_v3_nav2/config/nav2_params.yaml`` 的 footprint
    ``[[0.40, 0.35], ...]``（已含机械臂/绑扎枪外伸的 padding）。
    """

    data: np.ndarray
    resolution: float
    origin: tuple
    occupied_threshold: int = 50
    unknown_is_occupied: bool = True
    half_length: float = 0.40
    half_width: float = 0.35

    def __post_init__(self):
        self.data = np.asarray(self.data)
        if self.data.ndim != 2:
            raise ValueError("占据栅格 data 必须是二维数组 (height, width)")
        if self.resolution <= 0.0:
            raise ValueError("resolution 必须为正")
        if len(self.origin) != 2:
            raise ValueError("origin 必须是 (x, y)")
        self.origin = (float(self.origin[0]), float(self.origin[1]))

    @property
    def height(self):
        return self.data.shape[0]

    @property
    def width(self):
        return self.data.shape[1]

    def world_to_cell(self, x, y):
        """世界坐标 -> 格索引 (col, row)；不做越界检查。"""
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = int(math.floor((y - self.origin[1]) / self.resolution))
        return col, row

    def cell_center(self, col, row):
        """格索引 -> 格中心世界坐标。"""
        return (
            self.origin[0] + (col + 0.5) * self.resolution,
            self.origin[1] + (row + 0.5) * self.resolution,
        )

    def in_bounds(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def is_free_cell(self, col, row):
        """格是否可通行；越界视为不可通行。"""
        if not self.in_bounds(col, row):
            return False
        value = int(self.data[row, col])
        if value < 0:
            return not self.unknown_is_occupied
        return value < self.occupied_threshold

    def is_free_point(self, x, y):
        """世界点是否在自由格内。"""
        col, row = self.world_to_cell(x, y)
        return self.is_free_cell(col, row)

    def is_free_footprint(self, x, y, yaw, half_length=None, half_width=None):
        """矩形 footprint 在 (x, y, yaw) 处是否完全落在自由空间。

        遍历包围盒内每个格中心，变换到车体系判断是否落在矩形内；
        footprint 的四个角必须在地图范围内（地图是凸矩形，等价于整体在内）。
        """
        hl = self.half_length if half_length is None else half_length
        hw = self.half_width if half_width is None else half_width
        c = math.cos(yaw)
        s = math.sin(yaw)

        # 四个角必须在地图内，否则视为失败（保守）。
        for lx, ly in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
            wx = x + c * lx - s * ly
            wy = y + s * lx + c * ly
            if not (self.origin[0] <= wx <= self.origin[0] + self.width * self.resolution):
                return False
            if not (self.origin[1] <= wy <= self.origin[1] + self.height * self.resolution):
                return False

        radius = math.hypot(hl, hw)
        col0 = int(math.floor((x - radius - self.origin[0]) / self.resolution))
        col1 = int(math.floor((x + radius - self.origin[0]) / self.resolution))
        row0 = int(math.floor((y - radius - self.origin[1]) / self.resolution))
        row1 = int(math.floor((y + radius - self.origin[1]) / self.resolution))

        for row in range(max(0, row0), min(self.height - 1, row1) + 1):
            for col in range(max(0, col0), min(self.width - 1, col1) + 1):
                if self.is_free_cell(col, row):
                    continue
                cx, cy = self.cell_center(col, row)
                dx = cx - x
                dy = cy - y
                lx = c * dx + s * dy
                ly = -s * dx + c * dy
                if abs(lx) <= hl and abs(ly) <= hw:
                    return False
        return True

    def is_free_disc(self, x, y, radius):
        """半径 ``radius`` 的圆是否完全落在自由空间（**任意朝向安全**）。

        用于原地旋转安全包络：精对准阶段车体可能原地转向，碰撞监控的停车多边形
        （PolygonStop）随朝向扫出整个外接圆，因此不能只按某个朝向的矩形 footprint
        判空闲，必须按"圆内无任何占据/未知格"判定。

        保守口径：
        - 圆必须整体落在地图范围内（与 ``is_free_footprint`` 的四角检查一致）；
        - 只要某个非自由格的**方格本身**与圆相交（按点到格心最近点距离 <= radius）
          即判失败——比"格心落在圆内"更保守，避免半格误差漏判。
        """
        if radius <= 0.0:
            return True
        if (x - radius < self.origin[0]
                or x + radius > self.origin[0] + self.width * self.resolution
                or y - radius < self.origin[1]
                or y + radius > self.origin[1] + self.height * self.resolution):
            return False

        col0 = max(0, int(math.floor((x - radius - self.origin[0]) / self.resolution)))
        col1 = min(self.width - 1,
                   int(math.floor((x + radius - self.origin[0]) / self.resolution)))
        row0 = max(0, int(math.floor((y - radius - self.origin[1]) / self.resolution)))
        row1 = min(self.height - 1,
                   int(math.floor((y + radius - self.origin[1]) / self.resolution)))
        if col1 < col0 or row1 < row0:
            return False

        cols = np.arange(col0, col1 + 1)
        rows = np.arange(row0, row1 + 1)
        cx = self.origin[0] + (cols + 0.5) * self.resolution
        cy = self.origin[1] + (rows + 0.5) * self.resolution
        half = 0.5 * self.resolution
        dx = np.maximum(np.abs(cx - x) - half, 0.0)
        dy = np.maximum(np.abs(cy - y) - half, 0.0)
        dist2 = dx[None, :] ** 2 + dy[:, None] ** 2
        sub = self.data[row0:row1 + 1, col0:col1 + 1]
        block = sub >= self.occupied_threshold
        if self.unknown_is_occupied:
            block |= sub < 0
        return not bool(np.any(block & (dist2 <= radius * radius + 1e-12)))

    def clearance(self, x, y, max_radius):
        """到最近占据格中心的距离，上限为 max_radius（米）。"""
        if max_radius <= 0.0:
            return 0.0
        col0, row0 = self.world_to_cell(x, y)
        span = int(math.ceil(max_radius / self.resolution)) + 1
        best = float(max_radius)
        for row in range(max(0, row0 - span), min(self.height - 1, row0 + span) + 1):
            for col in range(max(0, col0 - span), min(self.width - 1, col0 + span) + 1):
                if self.is_free_cell(col, row):
                    continue
                cx, cy = self.cell_center(col, row)
                dist = math.hypot(cx - x, cy - y)
                if dist < best:
                    best = dist
        return best


# ─────────────────────────────────────────────────────────── map_server 地图读取
# 只解析 map_server 元数据里用到的键，够用且不引入 PyYAML 依赖。
_MAP_YAML_KEYS = ("image", "resolution", "origin", "negate",
                  "occupied_thresh", "free_thresh", "mode")


def _parse_scalar(text):
    """``'a'``/``"a"``/``1.0``/``[1, 2, 3]`` 这类 map yaml 标量。"""
    text = text.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in ("'", '"'):
        return text[1:-1]
    if text.startswith("[") and text.endswith("]"):
        body = text[1:-1].strip()
        if not body:
            return []
        return [float(item) for item in body.split(",") if item.strip()]
    try:
        return float(text)
    except ValueError:
        return text


def parse_map_yaml(text):
    """解析 map_server yaml 文本，返回元数据 dict（未知键保留为标量）。"""
    meta = {}
    for raw_line in str(text).splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        meta[key.strip()] = _parse_scalar(value)
    missing = [k for k in ("image", "resolution", "origin")
               if k not in meta]
    if missing:
        raise ValueError("地图 yaml 缺少必需键: %s" % ", ".join(missing))
    return meta


def read_pgm(path):
    """读 PGM（P5 二进制 / P2 ASCII），返回 ``(pixels[height, width], maxval)``。

    返回的像素按**图像行序**（第 0 行是图像顶部），转 OccupancyGrid 时再翻转。
    """
    with open(path, "rb") as handle:
        blob = handle.read()
    if blob[:2] not in (b"P5", b"P2"):
        raise ValueError("%s 不是 P5/P2 PGM（魔数 %r）"
                         % (path, blob[:2]))
    magic = blob[:2]
    idx = 2
    tokens = []
    while len(tokens) < 3:
        while idx < len(blob) and blob[idx:idx + 1].isspace():
            idx += 1
        if idx >= len(blob):
            raise ValueError("%s 头部不完整" % path)
        if blob[idx:idx + 1] == b"#":
            while idx < len(blob) and blob[idx:idx + 1] not in (b"\n", b"\r"):
                idx += 1
            continue
        start = idx
        while idx < len(blob) and not blob[idx:idx + 1].isspace():
            idx += 1
        tokens.append(int(blob[start:idx]))
    width, height, maxval = tokens
    if width <= 0 or height <= 0:
        raise ValueError("%s 尺寸非法 %dx%d" % (path, width, height))
    if maxval <= 0 or maxval > 255:
        raise ValueError("%s maxval=%d 不支持（仅 8 位）" % (path, maxval))
    idx += 1  # 头部与数据之间恰好一个空白字符
    count = width * height
    if magic == b"P5":
        pixels = np.frombuffer(blob[idx:idx + count], dtype=np.uint8)
        if pixels.size != count:
            raise ValueError("%s 像素数不足：%d/%d"
                             % (path, pixels.size, count))
        pixels = pixels.astype(np.int32)
    else:
        values = blob[idx:].split()
        if len(values) < count:
            raise ValueError("%s 像素数不足：%d/%d"
                             % (path, len(values), count))
        pixels = np.array([int(v) for v in values[:count]], dtype=np.int32)
    return pixels.reshape(height, width), maxval


def occupancy_from_pixels(pixels, maxval, negate=0, occupied_thresh=0.65,
                          free_thresh=0.196):
    """像素 -> OccupancyGrid 取值（100/0/-1），语义与 map_server trinary 一致。

    图像第 0 行是地图顶部，栅格第 0 行是地图底部，故输出按上下翻转。
    """
    pixels = np.asarray(pixels)
    if pixels.ndim != 2:
        raise ValueError("像素必须是二维数组")
    if maxval <= 0:
        raise ValueError("maxval 必须为正")
    if not (0.0 <= free_thresh <= occupied_thresh <= 1.0):
        raise ValueError("阈值需满足 0 <= free <= occupied <= 1")
    value = maxval - pixels if int(negate) else pixels
    prob = (maxval - value.astype(float)) / float(maxval)
    grid = np.full(prob.shape, -1, dtype=np.int8)
    grid[prob > occupied_thresh] = 100
    grid[prob < free_thresh] = 0
    return np.flipud(grid)


def from_map_yaml(path, occupied_threshold=50, unknown_is_occupied=True,
                  half_length=0.40, half_width=0.35):
    """从 map_server 风格 yaml 读入占据栅格。

    ``path`` 指向 yaml；``image`` 相对 yaml 所在目录解析。只支持
    ``mode: trinary``（map_server 默认），其它模式直接报错而不是猜语义。
    """
    yaml_path = os.fspath(path)
    with open(yaml_path, "r", encoding="utf-8") as handle:
        meta = parse_map_yaml(handle.read())
    mode = str(meta.get("mode", "trinary")).strip().strip("'\"") or "trinary"
    if mode != "trinary":
        raise ValueError("只支持 mode: trinary，实际为 %r" % mode)
    image = os.fspath(meta["image"])
    image_path = image if os.path.isabs(image) else os.path.join(
        os.path.dirname(os.path.abspath(yaml_path)), image)
    pixels, maxval = read_pgm(image_path)
    origin = meta["origin"]
    if len(origin) < 2:
        raise ValueError("origin 至少要有 x/y 两项，实际 %r" % (origin,))
    data = occupancy_from_pixels(
        pixels, maxval,
        negate=int(meta.get("negate", 0)),
        occupied_thresh=float(meta.get("occupied_thresh", 0.65)),
        free_thresh=float(meta.get("free_thresh", 0.196)))
    return OccupancyGrid2D(
        data=data,
        resolution=float(meta["resolution"]),
        origin=(float(origin[0]), float(origin[1])),
        occupied_threshold=int(occupied_threshold),
        unknown_is_occupied=bool(unknown_is_occupied),
        half_length=float(half_length),
        half_width=float(half_width))


class TransformedOccupancyAdapter:
    """把位于 ``grid_frame``（如 ``map``）的栅格适配到 ``task_frame``（如 ``target``）。"""

    def __init__(self, grid: OccupancyGrid2D, grid_from_task: Pose2D):
        self.grid = grid
        self.grid_from_task = grid_from_task

    def is_free_point(self, x, y):
        gx, gy = self.grid_from_task.transform_point(x, y)
        return self.grid.is_free_point(gx, gy)

    def is_free_footprint(self, x, y, yaw, half_length=None, half_width=None):
        gpose = self.grid_from_task.compose(Pose2D(x, y, normalize_angle(yaw)))
        return self.grid.is_free_footprint(
            gpose.x, gpose.y, gpose.yaw, half_length, half_width)

    def is_free_disc(self, x, y, radius):
        gx, gy = self.grid_from_task.transform_point(x, y)
        return self.grid.is_free_disc(gx, gy, radius)

    def clearance(self, x, y, max_radius):
        gx, gy = self.grid_from_task.transform_point(x, y)
        return self.grid.clearance(gx, gy, max_radius)

