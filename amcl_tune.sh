#!/bin/bash
# amcl_tune.sh - AMCL 定位参数三档开关
#
# 用法: ./amcl_tune.sh {track|tuned|orig|status|diff}
#
#   track  激光跟踪版（推荐）：每 1cm 就用激光修正，关掉随机粒子注入
#   tuned  温和版：只修 TF 时间戳和 base_frame，更新阈值偏保守
#   orig   原厂：livox_frame + alpha 0.09/0.05/0.02/0.02 + tolerance 2.0
#
# 三档说明（track 相对原厂的全部改动）:
#   base_frame_id       livox_frame -> base_link   雷达在车体前 0.3m，原地转会画圆
#   transform_tolerance 2.0 -> 0.3                 不再发未来 1.8s 的 TF
#   odom_alpha1~4       0.09/0.05/0.02/0.02 -> 0.1/0.1/0.05/0.05
#   update_min_d        0.25 -> 0.01               每 1cm 位移就修正（关键）
#   update_min_a        0.1  -> 0.02               每 1.15° 就修正
#   laser_max_beams     100  -> 180                更多约束，压走廊轴向退化
#   recovery_alpha_*    0.001/0.1 -> 0.0           关掉随机粒子注入（3m 跳变元凶）

P="$HOME/agilex_ws/src/ranger_ros/ranger_bringup/param/amcl_params.yaml"
O="$P.orig.20261118"     # 原厂
T="$P.tuned"             # 温和版
K="$P.track"             # 激光跟踪版
S="$P.stable"            # 稳定版（odom 干净后推荐）

if [ ! -f "$O" ]; then
    echo "错误: 找不到原始备份 $O"
    exit 1
fi

# status 里要用 rosnode/rosparam，非交互 shell 不读 .bashrc，这里手动补
if [ -f /opt/ros/noetic/setup.bash ]; then
    source /opt/ros/noetic/setup.bash 2>/dev/null
fi

case "$1" in
    stable)
        cp -p "$S" "$P"
        echo "[OK] 已启用：稳定版"
        echo "     odom 已由激光中值滤波保证干净，AMCL 回到保守策略不再帮倒忙"
        echo "     重启导航后生效"
        ;;
    track|on)
        cp -p "$K" "$P"
        echo "[OK] 已启用：激光跟踪版"
        echo "     每 1cm 就用激光修正，但会在静止时引入 1.3度/次的跳变"
        echo "     重启导航后生效"
        ;;
    tuned)
        cp -p "$T" "$P"
        echo "[OK] 已启用：温和版（更新阈值 0.15m，静置时不修正）"
        ;;
    orig|off)
        cp -p "$O" "$P"
        echo "[OK] 已还原：原厂参数"
        ;;
    status)
        echo "=== 文件里的当前参数 ==="
        grep -E '^(base_frame_id|transform_tolerance|odom_alpha[1-4]|update_min_[da]|laser_max_beams|recovery_alpha_(slow|fast)):' "$P" | sed 's/#.*//'
        echo
        echo "=== 运行时参数（与文件不一致说明还没重启）==="
        if rosnode list 2>/dev/null | grep -q '^/amcl$'; then
            for k in update_min_d update_min_a laser_max_beams base_frame_id; do
                printf '  %-20s %s\n' "$k" "$(rosparam get /amcl/$k 2>/dev/null)"
            done
        else
            echo "  amcl 未运行"
        fi
        echo
        if diff -q "$P" "$O" >/dev/null 2>&1; then
            echo "状态: 原厂"
        elif diff -q "$P" "$T" >/dev/null 2>&1; then
            echo "状态: 温和版（tuned）"
        elif diff -q "$P" "$K" >/dev/null 2>&1; then
            echo "状态: 激光跟踪版（track）"
        elif diff -q "$P" "$S" >/dev/null 2>&1; then
            echo "状态: 稳定版（stable）"
        else
            echo "状态: 已被手工改过"
        fi
        ;;
    diff)
        echo "=== 当前 vs 原厂 ==="
        diff "$O" "$P" || true
        ;;
    *)
        echo "用法: $0 {stable|track|tuned|orig|status|diff}"
        echo "  stable  稳定版（推荐，需配合激光中值滤波）"
        echo "  track   激光跟踪版"
        echo "  tuned   温和版"
        echo "  orig    原厂"
        echo "  status  查看文件参数 + 运行时参数"
        echo "  diff    看当前相对原厂改了什么"
        echo
        echo "改完必须重启导航（amcl 只在启动时读参数）:"
        echo "  roslaunch ranger_bringup navigation_4wd.launch"
        ;;
esac
