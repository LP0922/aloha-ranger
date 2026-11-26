#!/bin/bash
# 单独起 360° 激光（/scan_full），横移/倒车监护用
# 用法: bash ~/iqr/start_scanfull.sh        前台
#       tmux new-session -d -s scanfull /home/agilex/iqr/start_scanfull.sh
source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

exec roslaunch ranger_bringup scan_full.launch
