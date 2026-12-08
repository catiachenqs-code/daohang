#!/usr/bin/env python3
"""列出世界 SDF 中的静态障碍（含位姿），用于定位 (5.4~6.0, 2.5~3.2) 附近的 PolygonStop 触发源。"""
import re
import sys
import xml.etree.ElementTree as ET

for path in sys.argv[1:]:
    print("=" * 20, path)
    tree = ET.parse(path)
    root = tree.getroot()
    for model in root.iter("model"):
        name = model.get("name")
        pose_el = model.find("pose")
        pose = pose_el.text.strip() if pose_el is not None else "?"
        # 收集 box/cylinder 尺寸
        sizes = []
        for link in model.iter("link"):
            for col in link.iter("collision"):
                for box in col.iter("box"):
                    s = box.find("size")
                    if s is not None:
                        sizes.append("box " + s.text.strip())
                for cyl in col.iter("cylinder"):
                    r = cyl.find("radius")
                    h = cyl.find("length")
                    sizes.append("cyl r=%s h=%s" % (r.text.strip() if r is not None else "?",
                                                    h.text.strip() if h is not None else "?"))
            for vis in link.iter("visual"):
                for box in vis.iter("box"):
                    s = box.find("size")
                    if s is not None:
                        sizes.append("vbox " + s.text.strip())
        print("  %-34s pose=%-40s %s" % (name, pose, "; ".join(sorted(set(sizes)))))
