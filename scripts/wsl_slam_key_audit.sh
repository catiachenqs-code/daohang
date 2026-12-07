#!/bin/bash
# 核对 yaml 里的 slam_toolbox 参数是否真的生效。
# slam_toolbox 对 yaml 里不认识的键、非法的枚举取值都不报错，静默回到默认值，
# 拼错或写错的参数不会有任何提示，所以每个键都必须过这个审计。
# 检查三件事：
#   1. 键是否被节点声明（含收到第一帧扫描后才声明的，如 max_laser_range）；
#   2. 声明后的生效值是否等于 yaml 里写的值；
#   3. ceres_* 枚举取值是否是求解器认识的字面量（否则静默回退默认）。
# 用法：bash wsl_slam_key_audit.sh <yaml> [可执行名，默认 sync_slam_toolbox_node]
YAML="${1:?用法: wsl_slam_key_audit.sh <yaml> [可执行名]}"
EXE="${2:-sync_slam_toolbox_node}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-53}" ROS_LOCALHOST_ONLY=1
PRE=/tmp/slam_audit_pre.yaml
POST=/tmp/slam_audit_post.yaml
rm -f "$PRE" "$POST"

# use_sim_time 强制 false：没有 /clock 时 true 会让节点永远收不到有效时间，惰性参数不会声明
ros2 run slam_toolbox "$EXE" --ros-args --params-file "$YAML" -p use_sim_time:=false \
  >/tmp/slam_audit_node.log 2>&1 &
NODE_PID=$!
for i in $(seq 1 40); do
  ros2 node list 2>/dev/null | grep -q '^/slam_toolbox$' && break
  sleep 0.5
done
sleep 1
ros2 param dump /slam_toolbox > "$PRE" 2>/dev/null

python3 "$HERE/wsl_slam_feed_scan.py" >/tmp/slam_audit_feed.log 2>&1 &
FEED_PID=$!
for i in $(seq 1 40); do
  ros2 param get /slam_toolbox max_laser_range 2>&1 | grep -q "value is" && break
  sleep 0.5
done
sleep 1
ros2 param dump /slam_toolbox > "$POST" 2>/dev/null
kill "$FEED_PID" "$NODE_PID" 2>/dev/null
wait "$FEED_PID" "$NODE_PID" 2>/dev/null

python3 - "$YAML" "$PRE" "$POST" <<'PY'
import os, sys, yaml
yaml_path, pre_path, post_path = sys.argv[1:4]

def params(path):
    try:
        d = yaml.safe_load(open(path, encoding="utf-8")) or {}
    except OSError:
        return {}
    for top in d.values():
        if isinstance(top, dict) and "ros__parameters" in top:
            return top["ros__parameters"]
    return {}

want, pre, post = params(yaml_path), params(pre_path), params(post_path)
if not post:
    print("!! 没有取到节点参数（节点没起来？看 /tmp/slam_audit_node.log）")
    sys.exit(2)
lazy = sorted(set(post) - set(pre))

# ceres 枚举：默认字面量 + 求解器代码里比较过的字面量；其余值静默回退默认。
# 来源：slam_toolbox humble 分支 solvers/ceres_solver.cpp，默认值已与已安装版本的参数表核对。
ENUMS = {
    "ceres_linear_solver": ("SPARSE_NORMAL_CHOLESKY", {"SPARSE_SCHUR", "ITERATIVE_SCHUR", "CGNR"}),
    "ceres_preconditioner": ("JACOBI", {"IDENTITY", "SCHUR_JACOBI"}),
    "ceres_trust_strategy": ("LM", {"DOGLEG"}),
    "ceres_dogleg_type": ("TRADITIONAL_DOGLEG", {"SUBSPACE_DOGLEG"}),
    "ceres_loss_function": ("None", {"HuberLoss", "CauchyLoss"}),
}

print("== %s：%d 个键；节点声明 %d 个（其中收到扫描后才声明 %d 个：%s）==" % (
    os.path.basename(yaml_path), len(want), len(post), len(lazy), ", ".join(lazy) or "无"))
bad = 0
for k in sorted(want):
    v = want[k]
    if k == "use_sim_time":
        continue    # 审计时被强制覆盖为 false，不参与比较；实际值由启动文件决定
    if k not in post:
        print("  [未声明]   %-36s 节点不认识这个键，会被静默忽略" % k)
        bad += 1
        continue
    if str(post[k]) != str(v):
        print("  [值不一致] %-36s yaml=%r 生效=%r" % (k, v, post[k]))
        bad += 1
    if k in ENUMS:
        default, ok = ENUMS[k]
        if v != default and v not in ok:
            print("  [取值无效] %-36s %r 不是求解器认识的字面量，静默回退默认 %r（可选：%s）" % (
                k, v, default, ", ".join(sorted(ok))))
            bad += 1
print("== 问题键 %d 个 ==" % bad)
sys.exit(1 if bad else 0)
PY
