#!/bin/bash
# restart_ui.sh —— 只重启网页控制台（webui.py），不动 filt / fuse / loc / nav。
#
# 为什么需要：mission.py 改了以后，正在跑的 webui 里还是旧代码（import 早就
# 做完了），不重启就永远测的是老逻辑。整个 start_all --force 会把 odom 融合
# 和 scan_loc 一起重启（定位要重新收敛），代价太大，所以单独重启 ui。
#
# 做法：从旧进程的 /proc/<pid>/environ 里把 PATH / PYTHONPATH / LD_LIBRARY_PATH
# / ROS_* 抄过来，用同一套环境起新进程 —— 和 start_all.py 的 env_prefix 等价。
set -u
PORT="${1:-8080}"
NAME="${2:-loop1}"

PID=$(pgrep -f "python3 [^ ]*webui[.]py" | head -1 || true)
if [ -n "${PID:-}" ]; then
    ENVS=$(python3 - "$PID" <<'PY'
import sys
keep = ('PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH',
        'CMAKE_PREFIX_PATH', 'PKG_CONFIG_PATH')
out = []
for kv in open('/proc/%s/environ' % sys.argv[1], 'rb').read().split(b'\0'):
    if not kv:
        continue
    k, _, v = kv.partition(b'=')
    k, v = k.decode(), v.decode()
    if k in keep or k.startswith('ROS_'):
        out.append('%s=%s' % (k, v))
print(' '.join(out))
PY
)
else
    # 没有在跑的：退回 ROS 官方环境（够 webui 用，它只依赖 rospy/tf2）
    ENVS="PATH=$PATH PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages LD_LIBRARY_PATH=/opt/ros/noetic/lib ROS_MASTER_URI=http://localhost:11311 ROS_ROOT=/opt/ros/noetic/share/ros ROS_PACKAGE_PATH=/opt/ros/noetic/share ROS_ETC_DIR=/opt/ros/noetic/etc/ros ROS_DISTRO=noetic ROS_VERSION=1 ROS_PYTHON_VERSION=3"
    echo "没有在跑的 webui，用 ROS 默认环境起"
fi

tmux kill-session -t ui 2>/dev/null || true
pkill -f "python3 [^ ]*webui[.]py" 2>/dev/null || true
for i in $(seq 1 20); do
    pgrep -f "python3 [^ ]*webui[.]py" >/dev/null || break
    sleep 0.3
done

tmux new-session -d -s ui \
    "cd /home/agilex/iqr && exec env $ENVS /usr/bin/python3 webui.py --port $PORT --name $NAME"

for i in $(seq 1 20); do
    sleep 0.5
    code=$(curl -s -o /dev/null -w '%{http_code}' "http://127.0.0.1:$PORT/api/state" || true)
    [ "$code" = "200" ] && break
done
echo "HTTP $code"
pgrep -af "python3 [^ ]*webui[.]py" | sed 's/^/  pid /'
