import glob, os, re
words = ["minimum_travel_distance", "max_laser_range", "linear_update", "lifelong_min_trans_thresh", "lifelong_node_removal_score"]
files = sorted(p for p in glob.glob("/opt/ros/humble/lib/**/*", recursive=True)
               if os.path.isfile(p) and (".so" in p or "/slam_toolbox/" in p))
print("扫描文件数:", len(files))
for w in words:
    hit = []
    for p in files:
        try:
            if w.encode() in open(p, "rb").read():
                hit.append(os.path.basename(p))
        except OSError:
            pass
    print("%-30s -> %s" % (w, hit[:6] if hit else "无"))
