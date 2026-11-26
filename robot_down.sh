#!/bin/bash
# robot_down.sh - 一键停止整套系统
#
# 先优雅关闭节点，再杀 tmux 会话，最后兜底清理残留进程。
# 注意：最后一次 pkill 会把 roslaunch 启动的所有节点一并清掉。

set +u

echo "=== 停止系统 ==="

# 先让节点自己退出，比直接 SIGKILL 干净
# ranger_base_node 也列进来：它是 native 节点，关掉才会释放 can0，
# 否则下次 robot_up.sh 起新节点时会抢总线。
rosnode kill /move_base /amcl /map_server /scan_loc /ranger_base_node 2>/dev/null
sleep 2

echo "关闭 tmux 会话..."
tmux kill-session -t nav   2>/dev/null && echo "  nav   已停"
tmux kill-session -t loc   2>/dev/null && echo "  loc   已停"
tmux kill-session -t filt  2>/dev/null && echo "  filt  已停"
tmux kill-session -t lidar 2>/dev/null && echo "  lidar 已停"
tmux kill-session -t fuse  2>/dev/null && echo "  fuse  已停"
sleep 3

# 兜底：清掉 roslaunch 还没回收的子进程
pkill -9 -f 'roslaunch ranger_bringup' 2>/dev/null
pkill -9 -f 'scan_median_filter' 2>/dev/null
# odom_fusion 是 python 节点，roslaunch 的 pkill 抓不到，必须单独清
pkill -9 -f 'odom_fusion' 2>/dev/null
# scan_loc 同理
pkill -9 -f 'scan_loc' 2>/dev/null
for d in amcl move_base map_server ranger_base; do
    pkill -9 -f "/opt/ros/noetic/lib/$d/" 2>/dev/null
done
sleep 2

echo "关闭 rosmaster..."
tmux kill-session -t core 2>/dev/null && echo "  core  已停"
sleep 1
pkill -9 -f 'rosmaster' 2>/dev/null
pkill -9 -f 'rosout' 2>/dev/null
sleep 1

echo
echo "=== 残留检查 ==="
LEFT=$(ps -eo pid,cmd | grep -E 'rosmaster|roslaunch|/opt/ros/noetic/lib/|scan_median|odom_fusion|scan_loc' | grep -v grep | wc -l)
if [ "$LEFT" -eq 0 ]; then
    echo "已全部停止"
else
    echo "仍有 $LEFT 个相关进程:"
    ps -eo pid,cmd | grep -E 'rosmaster|roslaunch|/opt/ros/noetic/lib/|scan_median|odom_fusion|scan_loc' | grep -v grep | cut -c1-100
fi
