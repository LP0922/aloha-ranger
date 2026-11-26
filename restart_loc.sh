#!/bin/bash
# 只重启"雷达 -> 投影 -> 滤波 -> 定位"这一段，不动 nav / 底盘。
# 改完 point_to_scan.launch（比如加 target_frame）之后跑这个。
export TERM=xterm
source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

for s in loc filt lidar; do
    tmux kill-session -t "$s" 2>/dev/null
done
sleep 2
pkill -9 -f 'scan_loc\.py'           2>/dev/null
pkill -9 -f 'scan_median_filter'     2>/dev/null
pkill -9 -f 'pointcloud_to_laserscan' 2>/dev/null
pkill -9 -f 'livox_ros_driver'       2>/dev/null
sleep 3

tmux new-session -d -s lidar
tmux send-keys -t lidar "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; roslaunch ranger_bringup open_lidar.launch scan_topic:=/scan_filtered rf2o_odom_topic:=/odom_rf2o rf2o_publish_tf:=false" Enter
echo "lidar 已发，等 14s"
sleep 14

tmux new-session -d -s filt
tmux send-keys -t filt "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; python3 \$HOME/iqr/scan_median_filter.py _window:=3" Enter
echo "filt 已发，等 4s"
sleep 4

tmux new-session -d -s loc
tmux send-keys -t loc "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; python3 \$HOME/iqr/scan_loc.py" Enter
echo "loc 已发，等 12s"
sleep 12

echo "=== tmux ==="
tmux ls
echo "=== scan frame_id ==="
timeout 6 rostopic echo -n1 /scan_filtered/header/frame_id 2>&1 | head -2
echo "=== loc 日志尾 ==="
tmux capture-pane -t loc -p 2>/dev/null | tail -8
