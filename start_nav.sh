#!/bin/bash
# 起导航 + 底盘。rviz 需要 DISPLAY，没有的话 roslaunch 会整个退出去。
export TERM=xterm
export DISPLAY="${DISPLAY:-:0}"
source /opt/ros/noetic/setup.bash
source $HOME/agilex_ws/devel/setup.bash
exec roslaunch ranger_bringup navigation_4wd.launch scan_topic:=/scan_filtered use_amcl:=false
