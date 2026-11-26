#!/bin/bash
# ros_2_nav.sh —— 隔离出来的 ROS 命令（下半场）
#
# 只干一件事：roslaunch navigation_4wd.launch，里面带
#     map_server（发 /map） + move_base + ranger_base_node（底盘） + rviz
# use_amcl:=false —— 定位用 scan_loc.py，不让 amcl 发 map->odom，否则两个
# 发布者抢同一个 TF。
#
# 什么时候跑：
#   bash ~/iqr/ros_1_core_lidar.sh     # 1) roscore + 雷达
#   bash ~/iqr/start_all.sh            # 2) python 四个节点（含 scan_loc，先在待命）
#   bash ~/iqr/ros_2_nav.sh            # 3) 最后这个，/map 一到 scan_loc 就自动定位
#
# 顺序为什么是"定位在前、导航在后"：map 这个坐标系是 scan_loc 发的，map_server
# 在地图加载完约 5s 后 move_base 第一次查 base_link->map，若那时还没人发
# map->odom，就会刷 "target_frame map does not exist"。先起 scan_loc，它一看到
# /map（latch）就立刻全局搜索，约 3s 出结果，正好赶在超时之前。
#
# 停: tmux kill-session -t nav

set +u
# ssh 非交互调用时 TERM=dumb，tmux 里的程序会按哑终端处理，容易出怪事
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac
# rviz 要 DISPLAY。ssh 进来没有 DISPLAY，rviz 起不来会让整个 launch 退出，
# 连 map_server / 底盘也一起没了 —— 这是"导航莫名全挂"的最常见原因。
export DISPLAY="${DISPLAY:-:0}"

source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

echo "=== ROS 下半场：地图 + 导航 + 底盘 + rviz ==="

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

# rviz 能不能画，先探一下 DISPLAY，省得 roslaunch 整个退出
if command -v xdpyinfo >/dev/null 2>&1; then
    if timeout 3 xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
        echo "      DISPLAY=$DISPLAY 可用（rviz 能画）"
    else
        echo "      !! DISPLAY=$DISPLAY 打不开，rviz 会起不来并拖垮整个 launch"
        echo "         物理屏登录后在终端里跑本脚本；或先 export DISPLAY=:0"
        echo "         实在没有屏：把 launch 里的 rviz 注释掉再起"
        exit 1
    fi
fi

if pgrep -f 'navigation_4wd[.]launch' >/dev/null 2>&1; then
    echo "[1/1] 导航            launch 已在运行（跳过）"
elif tmux has-session -t nav 2>/dev/null; then
    echo "[1/1] 导航            会话 nav 在但 launch 不在，看 tmux attach -t nav"
else
    tmux kill-session -t nav 2>/dev/null
    tmux new-session -d -s nav \
        "export DISPLAY=$DISPLAY; \
source /opt/ros/noetic/setup.bash; source \$HOME/agilex_ws/devel/setup.bash; \
roslaunch ranger_bringup navigation_4wd.launch \
scan_topic:=/scan_filtered use_amcl:=false"
    echo "[1/1] 导航            启动中，等 18s ..."
    sleep 18
fi

# ---------------------------------------------------------------- 自检
# 全用 python 的 rospy / tf2 API，不用 rosnode rostopic 这些命令行。
python3 - <<'EOF'
import sys
import rospy, tf2_ros
rospy.init_node('iqr_chk_nav', anonymous=True, disable_signals=True)
try:
    import rosgraph
    pubs, subs, _ = rosgraph.Master('/iqr_chk_nav').getSystemState()
except Exception as e:
    print('      !! master 查不了：%s' % e); sys.exit(1)

pub = {}
for t, who in pubs:
    pub.setdefault(t, set()).update(who)
nodes = set()
for t, who in subs:
    nodes.update(who)
nodes.update(n for s in pub.values() for n in s)

for name, ok in [('map_server /map', '/map_server' in nodes and '/map' in pub),
                 ('move_base', '/move_base' in nodes),
                 ('底盘 ranger_base_node', '/ranger_base_node' in nodes),
                 ('rviz', '/rviz' in nodes)]:
    print('      %s %-22s %s' % ('[OK]' if ok else '[!!]', name,
                                 '在' if ok else '没有'))

if '/amcl' in nodes:
    print('      !! 检测到 /amcl，它会和 scan_loc 抢 map->odom')

buf = tf2_ros.Buffer()
lis = tf2_ros.TransformListener(buf)
try:
    t = buf.lookup_transform('map', 'base_link', rospy.Time(0), rospy.Duration(10))
    p = t.transform.translation
    print('      [OK] map->base_link 已通：x=%.2f y=%.2f' % (p.x, p.y))
except Exception as e:
    print('      [!!] map->base_link 取不到：%s' % e)
    print('           /map 有了但没人发 map->odom -> 看 tmux attach -t loc')
    sys.exit(2)
EOF

echo
# 车上有两块网卡（有线 192.168.32.x / 无线 192.168.1.x），hostname -I 第一条
# 未必是你浏览器能通的那条。按默认路由取主网卡 IP，再把候选都列出来。
IP=$(python3 -c "import socket;s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.connect(('8.8.8.8',80));print(s.getsockname()[0])" 2>/dev/null)
echo "全部起来了。浏览器开 http://${IP:-<车IP>}:8080 标点跑任务"
echo "（打不开就换另一块网卡的地址：hostname -I  得到 $(hostname -I)）"
