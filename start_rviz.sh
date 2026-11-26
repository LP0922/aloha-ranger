#!/bin/bash
# start_rviz.sh - 在物理屏(:0)上打开 rviz
# 用法: ./start_rviz.sh        在自己的终端前台跑（推荐）
#       ./start_rviz.sh bg     丢到 tmux 会话 rviz 里后台跑

export DISPLAY=:0
source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

# 用导航的那份配置（slam.rviz）：
# 它有 Map / Marker / LaserScan / RobotModel / costmap，
# mission.py 选点后的标记也从这里显示（话题 /mission_points）。
# 不要用 livox 的 display_point_cloud_ROS1.rviz：那份只有 Grid + PointCloud2，
# 地图都看不到，选点没法用。
RVIZ_CFG="$HOME/agilex_ws/src/ranger_ros/ranger_bringup/rviz/slam.rviz"

if [ "$1" = "bg" ]; then
    tmux kill-session -t rviz 2>/dev/null
    exec tmux new-session -s rviz "$0"
fi

exec rviz -d "$RVIZ_CFG"
