#!/bin/bash
# nav_reverse.sh -- 导航"允许倒车"参数开关
#
# 做两件事：
#   1) 改写 ranger_bringup 的 DWA 参数文件（持久化，重启导航后生效）
#   2) 如果 move_base 正在跑，用 dynamic_reconfigure 热更新，立刻生效不用重启
#
# 改动的两个参数：
#   min_vel_x:              -0.025  ->  -0.25   负值即允许后退，速度 0.25 m/s
#   forward_point_distance: 0.3     ->  0.0     DWA 用"车头前方 0.3m 的点"算目标
#                                               距离，倒车时这个点离目标更远，
#                                               等于一直惩罚倒车。归零后评分对称。
#
# 原始文件永久备份在同目录 *.orig.20261118，本脚本 off 就是从那恢复，不会丢。
#
# 用法:
#   ~/nav_reverse.sh on        启用倒车
#   ~/nav_reverse.sh off       恢复原厂
#   ~/nav_reverse.sh status    查看当前状态

# 注意：这里不能开 set -u。ROS 的 setup.bash 内部会引用未定义变量，
# 开了 -u 会导致 source 阶段静默退出（脚本什么都不输出就结束）。
# 脚本非交互执行不读 .bashrc，这里手动补环境
source /opt/ros/noetic/setup.bash 2>/dev/null
source "$HOME/agilex_ws/devel/setup.bash" 2>/dev/null

P="$HOME/agilex_ws/src/ranger_ros/ranger_bringup/param/4wd/base_local_planner_params.yaml"
O="${P}.orig.20261118"
R="${P}.reverse"

if [ ! -f "$O" ]; then
    echo "错误: 找不到原始备份 $O"
    echo "      没有备份就不敢动，先确认文件是否被手动删了。"
    exit 1
fi

# 热更新：move_base 在跑时直接改运行时参数
hot_update() {
    local vx="$1" fpd="$2"
    if rosnode list 2>/dev/null | grep -qx "/move_base"; then
        rosrun dynamic_reconfigure dynparam set \
            /move_base/DWAPlannerROS min_vel_x "$vx" >/dev/null 2>&1
        rosrun dynamic_reconfigure dynparam set \
            /move_base/DWAPlannerROS forward_point_distance "$fpd" >/dev/null 2>&1
        echo "  → 已热更新运行中的 move_base（无需重启）"
    else
        echo "  → move_base 未运行，改动将在下次启动导航时生效"
    fi
}

case "${1:-status}" in
    on)
        cp "$R" "$P" || { echo "写入失败"; exit 1; }
        echo "已启用倒车参数"
        hot_update -0.25 0.0
        echo "  min_vel_x              = -0.25"
        echo "  forward_point_distance = 0.0"
        ;;
    off)
        cp "$O" "$P" || { echo "恢复失败"; exit 1; }
        echo "已恢复原厂参数"
        hot_update -0.025 0.3
        echo "  min_vel_x              = -0.025"
        echo "  forward_point_distance = 0.3"
        ;;
    status)
        echo "文件: $P"
        if diff -q "$O" "$P" >/dev/null 2>&1; then
            echo "状态: 原厂参数（不可倒车）"
        else
            echo "状态: 已修改 —— 倒车模式"
            echo "--- 与原厂的差异 ---"
            diff "$O" "$P"
        fi
        echo
        if rosnode list 2>/dev/null | grep -qx "/move_base"; then
            echo "move_base: 正在运行"
        else
            echo "move_base: 未运行"
        fi
        ;;
    *)
        echo "用法: $0 {on|off|status}"
        exit 1
        ;;
esac
