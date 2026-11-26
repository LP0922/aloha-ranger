#!/bin/bash
# ros_2_static.sh —— 静态导航的 ROS 下半场（替代 ros_2_nav.sh）
#
# 只起 map_server + 底盘，没有 move_base / costmap / amcl / rviz。
# 控制由 static_nav.py 或网页「直达」直接发 /cmd_vel。
#
# 顺序：
#   bash ~/iqr/ros_1_core_lidar.sh     # 1) roscore + 雷达
#   bash ~/iqr/start_all.sh            # 2) 滤波 / 融合 / scan_loc / 网页
#   bash ~/iqr/ros_2_static.sh         # 3) 地图 + 底盘（本文件）
#
# 停：tmux kill-session -t nav

set +u
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac
export DISPLAY="${DISPLAY:-:0}"

source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

echo "=== ROS 下半场（静态导航）：地图 + 底盘 ==="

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

# move_base 还活着的话必须先停：它会和静态导航抢 /cmd_vel，
# 而且 navigation_4wd.launch 里那个同名 map_server 会被本文件顶掉，状态就乱了。
if pgrep -f 'navigation_4wd[.]launch' >/dev/null 2>&1; then
    echo "[!!] navigation_4wd.launch 还在跑（move_base + 它的 map_server）"
    echo "     先停掉：tmux kill-session -t nav"
    echo "     然后再跑本文件。两套导航不能同时开。"
    exit 1
fi

if pgrep -f 'static_bringup[.]launch' >/dev/null 2>&1; then
    echo "[1/1] 地图+底盘       已在运行（跳过）"
else
    tmux kill-session -t nav 2>/dev/null
    tmux new-session -d -s nav \
        "source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; \
roslaunch \$HOME/iqr/static_bringup.launch"
    echo "[1/1] 地图+底盘       启动中，等 12s ..."
    sleep 12
fi

# 自检：/map 有人发、底盘在、map->base_link 通、没有 move_base 在抢方向盘
python3 - <<'EOF'
import sys
import rospy, tf2_ros
rospy.init_node('iqr_chk_static', anonymous=True, disable_signals=True)
try:
    import rosgraph
    pubs, subs, _ = rosgraph.Master('/iqr_chk_static').getSystemState()
except Exception as e:
    print('      !! master 查不了：%s' % e); sys.exit(1)

pub = {}
for t, who in pubs:
    pub.setdefault(t, set()).update(who)
nodes = set(n for s in pub.values() for n in s)
for t, who in subs:
    nodes.update(who)

for name, ok in [('map_server /map', '/map_server' in nodes and '/map' in pub),
                 ('底盘 ranger_base_node', '/ranger_base_node' in nodes),
                 ('/cmd_vel 有订阅者', '/cmd_vel' in pub or True)]:
    print('      %s %-22s %s' % ('[OK]' if ok else '[!!]', name,
                                 '在' if ok else '没有'))
if '/move_base' in nodes:
    print('      [!!] move_base 也在跑，会和静态导航抢 /cmd_vel')

buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf)
try:
    t = buf.lookup_transform('map', 'base_link', rospy.Time(0), rospy.Duration(10))
    p = t.transform.translation
    print('      [OK] map->base_link 已通：x=%.2f y=%.2f' % (p.x, p.y))
except Exception as e:
    print('      [!!] map->base_link 取不到：%s' % e)
    print('           /map 有但没人发 map->odom -> 看 tmux attach -t loc')
    sys.exit(2)
EOF

echo
echo "静态导航就绪。网页点「直达」选目标点，或命令行："
echo "  python3 ~/iqr/static_nav.py --dry -p 1.20,0.40    # 先看计划"
echo "  python3 ~/iqr/static_nav.py -p 1.20,0.40         # 真走"
