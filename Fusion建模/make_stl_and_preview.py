# -*- coding: utf-8 -*-
"""
从 Fusion 脚本里的 CONFIG 生成两份「看得见」的产物：
  1. RangerMiniV3_示意.stl   —— binary STL，可直接拖进 Fusion / 用于答辩
  2. 预览_RangerMiniV3.html  —— 零依赖离线 3D 预览（Canvas 自绘，可拖拽旋转）

为什么用 ast 读 CONFIG？
  本机没有 Fusion 的 adsk 模块，直接 import 那个脚本会报错。
  用 ast.parse + ast.literal_eval 只把 CONFIG 这个「字典字面量」取出来，
  既不执行脚本、也不重复维护一份尺寸，保证两个交付物永远同源。

运行：python make_stl_and_preview.py
"""

import ast
import json
import math
import struct
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE / 'RangerMiniV3_ParamModel' / 'RangerMiniV3_ParamModel.py'
OUT_STL = HERE / 'RangerMiniV3_示意.stl'
OUT_HTML = HERE / '预览_RangerMiniV3.html'


def load_config():
    tree = ast.parse(SRC.read_text(encoding='utf-8'))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == 'CONFIG' for t in node.targets):
            return ast.literal_eval(node.value)
    raise RuntimeError('在 Fusion 脚本里找不到 CONFIG 字典')


C = load_config()

# ---------------------------------------------------------------------------
# 极简三角网格工具：不依赖 numpy / trimesh / cadquery（本机都没装）
# ---------------------------------------------------------------------------
PARTS = {}


def part(name, color):
    PARTS[name] = {'name': name, 'color': color, 'tris': []}


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(v):
    length = math.sqrt(sum(c * c for c in v)) or 1.0
    return (v[0] / length, v[1] / length, v[2] / length)


def tri(name, p0, p1, p2):
    n = norm(cross(sub(p1, p0), sub(p2, p0)))
    PARTS[name]['tris'].append([list(p0), list(p1), list(p2), list(n)])


def quad(name, a, b, c, d):
    tri(name, a, b, c)
    tri(name, a, c, d)


def box(name, center, length, width, height):
    """长方体，中心点 + 三向尺寸（单位 mm）。"""
    cx, cy, cz = center
    x0, x1 = cx - length / 2, cx + length / 2
    y0, y1 = cy - width / 2, cy + width / 2
    z0, z1 = cz - height / 2, cz + height / 2
    quad(name, (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1))  # +X
    quad(name, (x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1))  # -X
    quad(name, (x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1))  # +Y
    quad(name, (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1))  # -Y
    quad(name, (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1))  # +Z
    quad(name, (x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0))  # -Z


def rod(name, a, b, radius, segments=24):
    """任意方向的圆柱：从 a 到 b，用正交基 (u, v, d) 生成两圈顶点。
    车轮（轮轴沿 Y）、立柱（沿 Z）都用它，避免为每种朝向写一遍。
    """
    d = norm(sub(b, a))
    ref = (0, 0, 1) if abs(d[2]) < 0.9 else (1, 0, 0)
    u = norm(cross(d, ref))
    v = cross(d, u)
    ring_a, ring_b = [], []
    for i in range(segments):
        th = 2 * math.pi * i / segments
        ct, st = math.cos(th), math.sin(th)
        off = tuple(radius * (u[k] * ct + v[k] * st) for k in range(3))
        ring_a.append(tuple(a[k] + off[k] for k in range(3)))
        ring_b.append(tuple(b[k] + off[k] for k in range(3)))
    for i in range(segments):
        j = (i + 1) % segments
        quad(name, ring_a[i], ring_a[j], ring_b[j], ring_b[i])  # 侧面
        tri(name, b, ring_b[i], ring_b[j])                       # 顶端盖
        tri(name, a, ring_a[j], ring_a[i])                       # 底端盖


# ---------------------------------------------------------------------------
# 组装模型：与 Fusion 脚本 CONFIG 完全同源、同一套零件
# 坐标系：X 车头前进，Y 车身左侧，Z 向上；单位 mm
# ---------------------------------------------------------------------------
top_z = C['ground_clear'] + C['chassis_H']

part('Chassis 底盘', '#5b7fb5')
box('Chassis 底盘',
    (0, 0, C['ground_clear'] + C['chassis_H'] / 2),
    C['chassis_L'], C['chassis_W'], C['chassis_H'])

part('Wheels 四轮', '#3d4652')
half_wb, half_tr = C['wheelbase'] / 2, C['track'] / 2
for wx in (half_wb, -half_wb):
    for wy in (half_tr, -half_tr):
        rod('Wheels 四轮',
            (wx, wy - C['wheel_W'] / 2, C['wheel_R']),
            (wx, wy + C['wheel_W'] / 2, C['wheel_R']),
            C['wheel_R'], 24)

part('LiDAR 激光雷达', '#e08a1e')
rod('LiDAR 激光雷达',
    (C['lidar_x'], 0, top_z),
    (C['lidar_x'], 0, top_z + C['lidar_ped_H']),
    C['lidar_R'] * 0.6, 20)
rod('LiDAR 激光雷达',
    (C['lidar_x'], 0, top_z + C['lidar_ped_H']),
    (C['lidar_x'], 0, top_z + C['lidar_ped_H'] + C['lidar_H']),
    C['lidar_R'], 24)

part('ArmBase 机械臂底座', '#8d6bb0')
rod('ArmBase 机械臂底座',
    (C['armbase_x'], 0, top_z),
    (C['armbase_x'], 0, top_z + C['armbase_H']),
    C['armbase_R'], 24)

part('AnchorMarker 操作锚点', '#d64545')
ax = C['anchor_x']
rod('AnchorMarker 操作锚点', (ax, 0, 0), (ax, 0, C['anchor_H']),
    C['anchor_R'], 32)
box('AnchorMarker 操作锚点',
    (ax + C['arrow_L'] / 2, 0, C['anchor_H'] + C['arrow_H'] / 2),
    C['arrow_L'], C['arrow_W'], C['arrow_H'])

ALL_TRIS = [t for p in PARTS.values() for t in p['tris']]

# ---------------------------------------------------------------------------
# 1) 写 binary STL（80 字节头 + uint32 三角数 + 每三角 50 字节）
# ---------------------------------------------------------------------------
with OUT_STL.open('wb') as f:
    f.write(b'Ranger Mini V3 concept model - placeholder dimensions'.ljust(80, b'\0'))
    f.write(struct.pack('<I', len(ALL_TRIS)))
    for t in ALL_TRIS:
        # tri() 存的顺序是 [p0, p1, p2, n]，别写成 n, p0, p1, p2
        p0, p1, p2, n = t
        f.write(struct.pack('<12fH', *n, *p0, *p1, *p2, 0))

# ---------------------------------------------------------------------------
# 2) 生成离线预览 HTML：数据内嵌，file:// 直接打开，不需要任何 CDN
# ---------------------------------------------------------------------------
verts = [v for t in ALL_TRIS for v in t[0:3]]
bbox = {
    'x0': min(v[0] for v in verts), 'x1': max(v[0] for v in verts),
    'y0': min(v[1] for v in verts), 'y1': max(v[1] for v in verts),
    'z0': min(v[2] for v in verts), 'z1': max(v[2] for v in verts),
}


def rnd(v, k):
    return [round(x, k) for x in v]


data = {
    'parts': [
        {'name': p['name'], 'color': p['color'],
         'tris': [[rnd(t[0], 1), rnd(t[1], 1), rnd(t[2], 1), rnd(t[3], 3)]
                  for t in p['tris']]}
        for p in PARTS.values()
    ],
    'bbox': bbox,
}

HTML_TEMPLATE = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>Ranger Mini V3 示意模型 · 离线 3D 预览</title>
<style>
  :root { color-scheme: light; }
  * { box-sizing: border-box; }
  body {
    margin: 0; background: #f5f7fa; color: #1e2733;
    font-family: "Microsoft YaHei", "PingFang SC", system-ui, sans-serif;
  }
  header { padding: 18px 24px 10px; }
  h1 { margin: 0 0 6px; font-size: 19px; font-weight: 600; }
  .sub { font-size: 13px; color: #5b6878; line-height: 1.6; }
  .note {
    margin: 10px 24px 0; padding: 9px 12px; border-radius: 6px;
    background: #fff6e6; border: 1px solid #f0d9a8;
    font-size: 12.5px; color: #7a5518; line-height: 1.6;
  }
  .legend { display: flex; flex-wrap: wrap; gap: 8px 18px; padding: 12px 24px 4px; font-size: 12.5px; }
  .legend span { display: inline-flex; align-items: center; gap: 6px; }
  .swatch { width: 12px; height: 12px; border-radius: 3px; border: 1px solid rgba(0,0,0,.12); }
  #wrap { padding: 4px 24px 8px; }
  #cv {
    width: 100%; height: min(66vh, 620px); display: block;
    background: #ffffff; border: 1px solid #dfe5ec; border-radius: 10px;
    cursor: grab; touch-action: none;
  }
  #cv:active { cursor: grabbing; }
  .hint { padding: 6px 24px 20px; font-size: 12.5px; color: #6a7787; }
  kbd { padding: 1px 5px; border: 1px solid #cfd8e3; border-radius: 4px; background: #fff; font-size: 11px; }
</style>
</head>
<body>
<header>
  <h1>Ranger Mini V3 示意模型 · 离线 3D 预览</h1>
  <div class="sub">数据源：<code>RangerMiniV3_ParamModel.py</code> 的 CONFIG 字典 ｜ 同一份几何也已导出为 STL，可直接拖进 Fusion</div>
</header>
<div class="note">
  尺寸口径：所有数值均为<b>示意占位值</b>，不是 Ranger Mini V3 官方实测尺寸。按工程守则「结论强度 ≤ 数据强度」，请勿写入结题报告当实测参数。
</div>
<div class="legend" id="legend"></div>
<div id="wrap"><canvas id="cv"></canvas></div>
<div class="hint">
  拖动 = 旋转 ｜ 滚轮 = 缩放 ｜ 双击 = 复位 ｜
  坐标约定 <kbd>X 车头</kbd> <kbd>Y 左</kbd> <kbd>Z 上</kbd>；红色地面圆盘 + 箭头 = 操作锚点位姿 (x, y, yaw)
</div>
<script>
const DATA = __DATA__;
const canvas = document.getElementById('cv');
const ctx = canvas.getContext('2d');
const box = DATA.bbox;
const ox0 = (box.x0 + box.x1) / 2, oy0 = (box.y0 + box.y1) / 2, oz0 = (box.z0 + box.z1) / 2;
const span = Math.max(box.x1 - box.x0, box.y1 - box.y0, (box.z1 - box.z0) * 1.25);

let yaw = -0.62, pitch = 0.38, zoom = 1, drag = null;
const L = [-0.42, -0.52, 0.74];   // 世界空间固定光源，法线不用跟着转

function rotate(p) {
  const x = p[0] - ox0, y = p[1] - oy0, z = p[2] - oz0;
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const X = x * cy - y * sy, Y = x * sy + y * cy;
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  return [X, Y * cp - z * sp, z * cp + Y * sp];  // [屏幕X, 深度, 屏幕竖直]
}

function shade(hex, br) {
  const r = parseInt(hex.slice(1, 3), 16),
        g = parseInt(hex.slice(3, 5), 16),
        b = parseInt(hex.slice(5, 7), 16);
  const k = 0.38 + 0.62 * br;
  return 'rgb(' + Math.min(255, r * k | 0) + ',' + Math.min(255, g * k | 0) + ',' + Math.min(255, b * k | 0) + ')';
}

function draw() {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const s = Math.min(w, h) / span * 0.78 * zoom;
  const cx = w / 2, cy = h / 2 + (box.z1 - box.z0) * s * 0.10;

  const list = [];
  for (const p of DATA.parts) {
    for (const t of p.tris) {
      const A = rotate(t[0]), B = rotate(t[1]), Cc = rotate(t[2]);
      const depth = (A[1] + B[1] + Cc[1]) / 3;
      const n = t[3];
      const br = Math.max(0.25, n[0] * L[0] + n[1] * L[1] + n[2] * L[2]);
      list.push({ A, B, C: Cc, depth, br, color: p.color });
    }
  }
  list.sort((a, b) => b.depth - a.depth);   // 画家算法：远的先画

  for (const f of list) {
    ctx.beginPath();
    ctx.moveTo(cx + f.A[0] * s, cy - f.A[2] * s);
    ctx.lineTo(cx + f.B[0] * s, cy - f.B[2] * s);
    ctx.lineTo(cx + f.C[0] * s, cy - f.C[2] * s);
    ctx.closePath();
    ctx.fillStyle = shade(f.color, f.br);
    ctx.fill();
  }
}

const legend = document.getElementById('legend');
for (const p of DATA.parts) {
  const el = document.createElement('span');
  el.innerHTML = '<i class="swatch" style="background:' + p.color + '"></i>' + p.name;
  legend.appendChild(el);
}

canvas.addEventListener('pointerdown', e => {
  drag = { x: e.clientX, y: e.clientY, yaw, pitch };
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener('pointermove', e => {
  if (!drag) return;
  yaw = drag.yaw + (e.clientX - drag.x) * 0.008;
  pitch = Math.max(-0.15, Math.min(1.25, drag.pitch + (e.clientY - drag.y) * 0.006));
  draw();
});
canvas.addEventListener('pointerup', () => { drag = null; });
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  zoom = Math.max(0.4, Math.min(3.2, zoom * (e.deltaY > 0 ? 0.92 : 1.08)));
  draw();
}, { passive: false });
canvas.addEventListener('dblclick', () => { yaw = -0.62; pitch = 0.38; zoom = 1; draw(); });
window.addEventListener('resize', draw);
draw();
</script>
</body>
</html>
'''

html = HTML_TEMPLATE.replace('__DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')))
OUT_HTML.write_text(html, encoding='utf-8')

print('CONFIG 来源:', SRC.name)
print('零件数:', len(PARTS), ' 三角面数:', len(ALL_TRIS))
print('包围盒 (mm):', {k: round(v, 1) for k, v in bbox.items()})
print('STL :', OUT_STL, OUT_STL.stat().st_size, 'bytes')
print('HTML:', OUT_HTML, OUT_HTML.stat().st_size, 'bytes')
