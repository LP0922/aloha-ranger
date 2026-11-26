#!/bin/bash
# ros_1_core_lidar.sh —— 隔离出来的 ROS 命令（上半场）
#
# 只干两件事：roscore，然后雷达组（Livox 驱动 + 点云转 2D + rf2o）。
# 本文件里没有一行 python 节点，四个 python 节点归 start_all.sh 管。
# 这么拆的原因：roslaunch 里任何一个节点起不来，整个 launch 会退出，连带
# 把别的节点一起带走。放到独立的 tmux 会话里，它崩只崩 core / lidar 两个
# 会话，python 那半边（滤波、融合、定位、网页）照常活着。
#
# 顺序:
#   1) bash ~/iqr/ros_1_core_lidar.sh     ← 先这个，把 roscore + 雷达拉起来
#   2) bash ~/iqr/start_all.sh            ← 再 python 侧
#   3) bash ~/iqr/ros_2_nav.sh            ← 最后地图 + 导航 + 底盘
#
# 停: bash ~/iqr/robot_down.sh（全部）/ tmux kill-session -t lidar（只停雷达）

set +u
# ssh 非交互调用时 TERM=dumb，tmux 里的程序会按哑终端处理，容易出怪事
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac
source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

echo "=== ROS 上半场：roscore + 雷达组 ==="

# ---------------------------------------------------------------- 0) 探测函数
# 判断"已经在跑"不能只看 tmux 会话名：手工起过的 roscore / roslaunch 不在
# tmux 里，这时再起一份就是重复节点（livox 驱动会抢端口、状态又拿不到）。
probe_master() {
python3 - <<'EOF'
import socket, sys, os, re
uri = os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')
m = re.match(r'https?://([^:/]+):(\d+)', uri)
host, port = (m.group(1), int(m.group(2))) if m else ('127.0.0.1', 11311)
host = '127.0.0.1' if host in ('localhost', '0.0.0.0') else host
s = socket.socket(); s.settimeout(1.0)
try:
    s.connect((host, port)); sys.exit(0)
except Exception:
    sys.exit(1)
finally:
    s.close()
EOF
}

# ---------------------------------------------------------------- 1) roscore
if probe_master; then
    echo "[1/2] roscore         已在运行（跳过）"
elif tmux has-session -t core 2>/dev/null; then
    echo "[1/2] roscore         会话 core 在但 11311 没应答，看 tmux attach -t core"
    exit 1
else
    tmux kill-session -t core 2>/dev/null
    tmux new-session -d -s core \
        "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; roscore"
    echo "[1/2] roscore         启动中，等 6s ..."
    sleep 6
fi

if probe_master; then
    echo "      rosmaster 在 11311 应答"
else
    echo "      !! rosmaster 没起来，看 tmux attach -t core"
    exit 1
fi

# ---------------------------------------------------------------- 2) 雷达组
# rf2o_publish_tf:=false —— odom->base_link 交给 odom_fusion.py 发，
# 否则 rf2o 和融合节点会各发一份同名的 TF，下游开始抽风。
if pgrep -f 'open_lidar[.]launch' >/dev/null 2>&1; then
    echo "[2/2] 雷达组          launch 已在运行（跳过）"
elif pgrep -f 'livox_ros_driver|livox_lidar_publisher' >/dev/null 2>&1; then
    echo "[2/2] 雷达组          驱动已在运行（跳过）"
else
    tmux kill-session -t lidar 2>/dev/null
    tmux new-session -d -s lidar \
        "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; \
roslaunch ranger_bringup open_lidar.launch \
scan_topic:=/scan_filtered rf2o_odom_topic:=/odom_rf2o rf2o_publish_tf:=false"
    echo "[2/2] 雷达组          启动中，等 14s ..."
    sleep 14
fi

# 检查 /scan 有没有真的出数据（python 判，不用 rostopic）
python3 - <<'EOF'
import sys
import rospy
from sensor_msgs.msg import LaserScan
rospy.init_node('iqr_chk_lidar', anonymous=True, disable_signals=True)
try:
    m = rospy.wait_for_message('/scan', LaserScan, timeout=10.0)
    fin = sum(1 for r in m.ranges if r == r and r < 1e5)
    print('      /scan 有数据：%d 个有效点，frame_id=%s' % (fin, m.header.frame_id))
    if m.header.frame_id not in ('base_link', 'livox_frame'):
        print('      !! frame_id 异常，检查 point_to_scan_360.launch 的 target_frame')
    sys.exit(0)
except Exception as e:
    print('      !! /scan 10s 没数据：%s' % e)
    print('         看 tmux attach -t lidar，确认 MID360 网线/供电')
    sys.exit(1)
EOF

echo
echo "ROS 上半场完成。下一步：bash ~/iqr/start_all.sh"
