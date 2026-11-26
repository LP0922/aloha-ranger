#!/bin/bash
# start_all.sh —— 一行启动 python 侧全部节点
#
# 这个文件里**没有**任何 roscore / roslaunch / rosrun：ROS 那一半在
#   ros_1_core_lidar.sh （roscore + 雷达组）
#   ros_2_nav.sh         （地图 + 导航 + 底盘 + rviz）
# 这里只做一件事：把 ROS 的 Python 包路径装进环境变量，然后交给 start_all.py。
# 后面四条 source 不是"启动 ROS"，只是让 python3 能 import rospy / tf2_ros，
# 它不会拉起任何节点，也不会因为某个节点起不来而退出。
#
# 用法:
#   ./start_all.sh               启动全部（已在跑的跳过）
#   ./start_all.sh status        只看状态
#   ./start_all.sh stop          停掉这 4 个节点
#   ./start_all.sh restart       全部重启
#   ./start_all.sh --port 8088 --name loop2
#   ./start_all.sh --no-fuse     不启用融合

set +u
# ssh 非交互调用时 TERM=dumb，tmux 里的程序会按哑终端处理，容易出怪事
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac
source /opt/ros/noetic/setup.bash        2>/dev/null
source "$HOME/agilex_ws/devel/setup.bash" 2>/dev/null

exec python3 "$HOME/iqr/start_all.py" "$@"
