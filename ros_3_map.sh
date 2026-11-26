#!/bin/bash
# ros_3_map.sh —— 建图：gmapping + 底盘 + rviz（替代 ros_2_nav.sh）
#
# 顺序：
#   bash ~/iqr/ros_1_core_lidar.sh      # 1) roscore + 雷达 + rf2o
#   bash ~/iqr/start_all.sh --map       # 2) 滤波 + odom 融合（不起 scan_loc）
#   bash ~/iqr/ros_3_map.sh             # 3) 本文件：gmapping + 底盘 + rviz
#
# 走完一圈：bash ~/iqr/save_map.sh [名字]    # 默认覆盖 test
# 建完切回导航：先 tmux kill-session -t nav，再 ros_2_static.sh / ros_2_nav.sh

set +u
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac
export DISPLAY="${DISPLAY:-:0}"

source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

echo "=== ROS 下半场（建图）：gmapping + 底盘 + rviz ==="

if ! python3 - <<'EOF'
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
then
    echo "[!!] rosmaster 不在，先跑 bash ~/iqr/ros_1_core_lidar.sh"
    exit 1
fi

# scan_loc 必须停：它和 gmapping 都发 map->odom，两个发布者建出来的图是歪的
if pgrep -f 'scan_loc[.]py' >/dev/null 2>&1; then
    echo "[!!] scan_loc.py 还在跑 —— 建图前必须停掉"
    echo "     tmux kill-session -t loc"
    echo "     （它和 gmapping 都发 map->odom，地图坐标系会每帧跳一次）"
    exit 1
fi

# 导航/静态导航那一套也在抢：move_base 会发 /cmd_vel，map_server 会和 gmapping
# 抢 /map 的发布权
if pgrep -f 'navigation_4wd[.]launch' >/dev/null 2>&1 \
   || pgrep -f 'static_bringup[.]launch' >/dev/null 2>&1; then
    echo "[!!] 导航那一套还在跑（move_base / map_server）"
    echo "     先停掉：tmux kill-session -t nav"
    exit 1
fi

# rviz 有 DISPLAY 才敢起，否则整个 launch 会被它拖死
RVIZ=true
if ! xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
    echo "[..] DISPLAY=${DISPLAY} 打不开，跳过 rviz（地图照样建）"
    RVIZ=false
fi

if pgrep -f 'mapping_4wd[.]launch' >/dev/null 2>&1; then
    echo "[1/1] gmapping        已在运行（跳过）"
else
    tmux kill-session -t nav 2>/dev/null
    # DISPLAY 必须写在 tmux 命令里：tmux 新会话继承的是 tmux **server** 的环境，
    # 外面 shell 里 export 的它看不见，rviz 会连不上 X 然后 "finished cleanly" 秒退。
    tmux new-session -d -s nav \
        "export DISPLAY=${DISPLAY}; \
source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; \
roslaunch \$HOME/iqr/mapping_4wd.launch rviz:=$RVIZ"
    echo "[1/1] gmapping        启动中，等 15s ..."
    sleep 15
fi

# 自检：激光/融合/底盘/gmapping，以及 odom->base_link 通不通
python3 - <<'EOF'
import sys
import rospy, tf2_ros
rospy.init_node('iqr_chk_map', anonymous=True, disable_signals=True)
try:
    import rosgraph
    pubs, subs, _ = rosgraph.Master('/iqr_chk_map').getSystemState()
except Exception as e:
    print('      !! master 查不了：%s' % e); sys.exit(1)

pub = {}
for t, who in pubs:
    pub.setdefault(t, set()).update(who)
nodes = set(n for s in pub.values() for n in s)
for t, who in subs:
    nodes.update(who)

for name, ok in [('/scan_filtered 有发布者', '/scan_filtered' in pub),
                 ('gmapping', '/slam_gmapping' in nodes),
                 ('底盘 ranger_base_node', '/ranger_base_node' in nodes),
                 ('odom_fusion', '/odom_fusion' in nodes),
                 ('rviz（看地图用）', '/rviz_map' in nodes)]:
    print('      %s %-24s %s' % ('[OK]' if ok else '[..]', name,
                                 '在' if ok else '没有'))

for bad in ('/scan_loc', '/amcl'):
    if bad in pub.get('/tf', set()):
        print('      [!!] %s 还在发 /tf，地图会歪，立刻 tmux kill-session -t loc' % bad)

buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf)
try:
    buf.lookup_transform('odom', 'base_link', rospy.Time(0), rospy.Duration(8))
    print('      [OK] odom->base_link   已通')
except Exception as e:
    print('      [!!] odom->base_link 取不到：%s' % e)
    print('           看 tmux attach -t fuse（融合节点没在发 TF）')
    sys.exit(2)

# gmapping 要收到第一帧 scan + odom 才发 /map，多等几秒
from nav_msgs.msg import OccupancyGrid
ok_map = False
for _ in range(8):
    try:
        m = rospy.wait_for_message('/map', OccupancyGrid, timeout=2.5)
        print('      [OK] /map              %.0fx%.0f @ %.2fm  (gmapping 已在出图)'
              % (m.info.width, m.info.height, m.info.resolution))
        ok_map = True
        break
    except Exception:
        pass
if not ok_map:
    print('      [..] /map 还没出来 —— 可能要等底盘动一下'
          '（gmapping 收到 scan + odom 才建图）')
EOF

echo
echo "建图就绪。开遥控或键盘让车走一圈（慢点，四轮四转可以横移）。"
echo "  键盘遥控：  python3 ~/iqr/map_teleop.py      # w/s 前后 a/d 转向 q/e 横移 空格停"
echo "  走完存图：  bash ~/iqr/save_map.sh              # 覆盖 test"
echo "              bash ~/iqr/save_map.sh mymap        # 存成 mymap"
echo
echo "--------------------------------------------------------"
echo " 本脚本到此结束（已返回 shell，Ctrl+C 不会再有任何反应）。"
echo " gmapping / 底盘 / rviz 跑在 tmux 会话 nav 里，是**后台**进程。"
echo " 想看它们的输出：  tmux attach -t nav      （Ctrl+B 然后 D 退出查看，不会杀进程）"
echo " 想停建图：        tmux kill-session -t nav"
echo "--------------------------------------------------------"
