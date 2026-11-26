#!/bin/bash
# save_map.sh [名字] —— 把 gmapping 当前那张地图存成 pgm + yaml
#
#   bash ~/iqr/save_map.sh              # 名字默认 test，覆盖导航用的那张
#   bash ~/iqr/save_map.sh mymap        # 存成 mymap.pgm / mymap.yaml
#
# 会先把同名的旧图备份成 <名字>.pgm.bak.<时间戳>，万一建坏了能换回来。
# 存完要重启定位，否则 scan_loc 还在用旧图（它只在启动时加载一次）。

set +u
case "${TERM:-dumb}" in dumb|'') export TERM=xterm ;; esac

source /opt/ros/noetic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"

NAME="${1:-test}"
DIR="$HOME/agilex_ws/src/ranger_ros/ranger_bringup/maps"
PREFIX="$DIR/$NAME"

if [ ! -d "$DIR" ]; then
    echo "[!!] 地图目录不存在：$DIR"
    exit 1
fi

# /map 有没有人发（gmapping 在跑）
if ! python3 - <<'EOF'
import sys
import rospy
from nav_msgs.msg import OccupancyGrid
rospy.init_node('iqr_chk_save', anonymous=True, disable_signals=True)
try:
    m = rospy.wait_for_message('/map', OccupancyGrid, timeout=5.0)
except Exception as e:
    print('[!!] 5s 内没收到 /map：%s' % e)
    sys.exit(1)
n = sum(1 for v in m.data if v > 50) if len(m.data) < 4000000 else -1
print('      /map %.0fx%.0f @ %.2fm，占用格 %s'
      % (m.info.width, m.info.height, m.info.resolution,
         '（太大，不数了）' if n < 0 else n))
if n == 0:
    print('[!!] 地图是空的（一个障碍格都没有），先让车走一圈再存')
    sys.exit(1)
EOF
then
    echo "      gmapping 是不是没在跑？tmux attach -t nav 看看"
    exit 1
fi

# 备份同名旧图
TS=$(date +%m%d-%H%M%S)
for ext in pgm yaml; do
    if [ -f "$PREFIX.$ext" ]; then
        cp -f "$PREFIX.$ext" "$PREFIX.$ext.bak.$TS"
        echo "      已备份 $NAME.$ext -> $NAME.$ext.bak.$TS"
    fi
done

echo "=== 保存到 $PREFIX.{pgm,yaml} ==="
rosrun map_server map_saver -f "$PREFIX"
rc=$?

if [ $rc -ne 0 ]; then
    echo "[!!] map_saver 失败（rc=$rc）"
    exit $rc
fi

ls -l "$PREFIX.pgm" "$PREFIX.yaml" 2>/dev/null
echo
echo "存好了。yaml 内容："
cat "$PREFIX.yaml"
echo
echo "接下来（换图必须重启定位，scan_loc 只在启动时读一次地图）："
echo "  建图模式 -> 导航模式："
echo "    tmux kill-session -t nav                 # 停 gmapping"
echo "    bash ~/iqr/start_all.sh restart          # 重建 滤波/融合/定位/网页"
if [ "$NAME" != "test" ]; then
    echo
    echo "  ⚠ 你存的名字是 $NAME，但导航/静态导航都写死了读 test.yaml。"
    echo "     要用这张图，两种办法："
    echo "       1) 改 navigation_4wd.launch / static_bringup.launch 里的地图路径"
    echo "       2) 或者再存一次不带名字的：bash ~/iqr/save_map.sh"
fi
