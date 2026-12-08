#!/usr/bin/env python3
"""量 rebar_mesh_5x5.obj 顶点包围盒，确认网片几何中心是否在模型原点。"""
import glob
import os

import numpy as np

BASE = "/mnt/d/导航/仿真(1)/ranger_laboratory_navigation_ws_20260923/src/ranger_mini_v3_gazebo/models/rebar_mesh_5x5/meshes"
paths = glob.glob(os.path.join(BASE, "*.obj"))
print(paths)
for f in paths:
    vs = []
    for line in open(f, encoding="utf-8", errors="ignore"):
        if line.startswith("v "):
            vs.append([float(x) for x in line.split()[1:4]])
    v = np.array(vs)
    print(os.path.basename(f), v.shape)
    for i, ax in enumerate("xyz"):
        print("  %s: %.4f .. %.4f  (中心 %.4f, 跨度 %.4f)"
              % (ax, v[:, i].min(), v[:, i].max(),
                 0.5 * (v[:, i].min() + v[:, i].max()),
                 v[:, i].max() - v[:, i].min()))
    # 统计唯一坐标值，看筋线位置
    for i, ax in enumerate("xy"):
        u = np.unique(np.round(v[:, i], 3))
        print("  %s 唯一值(%d): %s" % (ax, u.size, u[:20].tolist()))
