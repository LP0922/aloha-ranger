#!/bin/bash
# robot_up.sh - 一键启动整套系统
#
# 启动顺序（顺序不能乱）：
#   0. CAN 总线         —— can0 必须 UP，否则底盘节点起不来（需手工 sudo）
#   1. rosmaster        —— 独立会话，避免杀 roslaunch 时把 master 一起带走
#   2. 雷达组           —— Livox 驱动 + pointcloud_to_laserscan + rf2o
#   3. 激光中值滤波     —— 发布 /scan_filtered，rf2o 和 amcl 都吃这个
#   4. odom 融合        —— 底盘轮速 + 激光里程计融合，发 /odom 和 odom->base_link
#   5. 导航             —— map_server + amcl + move_base + 底盘（ranger_mini_v2）
#
# 关于 CAN:
#   setup_can2usb.bash 要 sudo 密码，脚本不能替你跑。can0 一旦 UP 会一直保持，
#   只有重启或拔插 USB-CAN 后才需要重新执行一次。
#   底盘节点 /ranger_base_node 由 navigation_4wd.launch 带起来（含 ranger_mini_v2），
#   它发的 /ranger_base_node/odom 是融合节点的预测源，缺了融合就退化成纯 rf2o。
#
# 用法: ./robot_up.sh              启动全部（已在跑的会跳过）
#       FUSE=0 ./robot_up.sh       跳过融合，回到原厂纯激光里程计
#       ./robot_up.sh status       只看状态
#
# 关于 FUSE:
#   FUSE=1（默认）rf2o 让出 /odom 和 TF，改由 odom_fusion.py 发布。
#                融合能把 rf2o 的单帧跳变压掉 90%，同时保持 50Hz 平滑。
#   FUSE=0        老路子，rf2o 自己发 /odom 和 TF。
#   ⚠ 融合节点必须在导航之前起，否则 amcl 起来时没有 odom->base_link。

set +u
# 通过 ssh 非交互调用时没有 TERM，tmux 会直接起不来（表现为 session 立刻消失）。
# 给个兜底值，从终端直接跑时不会覆盖原有 TERM。
export TERM="${TERM:-xterm}"
# rviz 要 DISPLAY，通过 ssh 起脚本时没有，rviz 崩会连累整个 nav launch 退出。
# 物理屏上的会话是 :0（who 能看到 agilex :0）。
export DISPLAY="${DISPLAY:-:0}"
SRC='source /opt/ros/noetic/setup.bash; source $HOME/agilex_ws/devel/setup.bash'

# 融合开关：1=启用（默认），0=退回原厂
FUSE=${FUSE:-1}
# 定位方式：scan=scan_loc.py（默认，扫描对地图匹配） / amcl=老方案
LOC=${LOC:-scan}

if [ "$FUSE" = "1" ]; then
    # rf2o 让出 /odom 和 TF 给融合节点
    LIDAR_ARGS="scan_topic:=/scan_filtered rf2o_odom_topic:=/odom_rf2o rf2o_publish_tf:=false"
else
    LIDAR_ARGS="scan_topic:=/scan_filtered"
fi

# 让本脚本也能用 rosnode 查询
source /opt/ros/noetic/setup.bash 2>/dev/null
source "$HOME/agilex_ws/devel/setup.bash" 2>/dev/null

running() {
    rosnode list 2>/dev/null | grep -qx "$1"
}

status() {
    local all_ok=1
    echo "=== tmux 会话 ==="
    tmux ls 2>/dev/null || echo "  (无)"
    echo
    echo "=== CAN 总线 ==="
    if ip link show can0 2>/dev/null | grep -q "state UP"; then
        local br
        br=$(ip -details link show can0 2>/dev/null | grep -o 'bitrate [0-9]*' | head -1)
        printf '  can0 %-38s\n' "已 UP (${br#bitrate } bps)"
    else
        printf '  can0 %-38s\n' "不可用 —— 先跑 setup_can2usb.bash"
        all_ok=0
    fi
    echo
    echo "=== 关键节点（融合: $([ "$FUSE" = "1" ] && echo 启用 || echo 关闭)；定位: $LOC）==="
    local nodes="/rosout /livox_lidar_publisher2 /pointcloud_to_laserscan \
/scan_median_filter /move_base /map_server /ranger_base_node"
    if [ "$LOC" = "amcl" ]; then
        nodes="$nodes /amcl"
    else
        nodes="$nodes /scan_loc"
    fi
    if [ "$FUSE" = "1" ]; then
        nodes="$nodes /odom_fusion"
    else
        nodes="$nodes /rf2o_laser_odometry"
    fi
    for n in $nodes; do
        if running "$n"; then
            printf '  %-26s 运行中\n' "$n"
        else
            printf '  %-26s 缺失\n' "$n"
            all_ok=0
        fi
    done
    echo
    echo "=== 关键话题 ==="
    local topics="/scan /scan_filtered /odom /tf"
    [ "$FUSE" = "1" ] && topics="$topics /odom_rf2o"
    for t in $topics; do
        local r
        r=$(timeout 4 rostopic hz "$t" 2>/dev/null | grep -o 'average rate: [0-9.]*' | head -1)
        printf '  %-16s %s\n' "$t" "${r:-无数据}"
    done
    echo
    if [ "$all_ok" = "1" ]; then
        echo "结论: 定位链路完整"
    else
        echo "结论: 有缺失，执行 ./robot_up.sh 补齐"
    fi
}

if [ "$1" = "status" ]; then
    status
    exit 0
fi

echo "=== 启动检查 ==="

# 0. CAN 总线（底盘驱动的前提）
#    setup_can2usb.bash 里有 sudo，需要密码，脚本不能替你输。
#    这里只做检查 + 明确提示，can0 没起来就不要往下走。
if ip link show can0 2>/dev/null | grep -q "state UP"; then
    echo "[0/6] CAN 总线          can0 已 UP"
else
    echo "[0/6] CAN 总线          can0 不可用，中止"
    echo
    echo "  一次性解决（只需输一次密码，之后开机自启）："
    echo "    sudo bash ~/iqr/can_setup_once.sh"
    echo
    echo "  只想这次拉起（每次重启/拔插后都要重跑）："
    echo "    rosrun ranger_bringup setup_can2usb.bash"
    echo "  等价于："
    echo "    sudo modprobe gs_usb"
    echo "    sudo ip link set can0 up type can bitrate 500000"
    echo
    echo "  不解决的后果：ranger_base_node 起不来 -> /ranger_base_node/odom 没有"
    echo "  -> 融合节点只剩 rf2o 一半 -> 底盘收不到速度指令，车不动。"
    exit 1
fi

# 1. rosmaster
if running /rosout; then
    echo "[1/6] rosmaster        已运行"
else
    tmux kill-session -t core 2>/dev/null
    tmux new-session -d -s core "bash -lc 'source /opt/ros/noetic/setup.bash; roscore'"
    echo "[1/6] rosmaster        启动中..."
    sleep 6
fi

# 2. 雷达组
if running /livox_lidar_publisher2; then
    echo "[2/6] 雷达组          已运行"
else
    tmux kill-session -t lidar 2>/dev/null
    tmux new-session -d -s lidar "bash -lc '$SRC; roslaunch ranger_bringup open_lidar.launch $LIDAR_ARGS'"
    echo "[2/6] 雷达组          启动中（等待 14s）..."
    sleep 14
fi

# 3. 中值滤波（关键：rf2o 和 amcl 都依赖 /scan_filtered）
if running /scan_median_filter; then
    echo "[3/6] 激光中值滤波    已运行"
else
    tmux kill-session -t filt 2>/dev/null
    tmux new-session -d -s filt "bash -lc '$SRC; python3 \$HOME/iqr/scan_median_filter.py _window:=3'"
    echo "[3/6] 激光中值滤波    启动中（等待 6s）..."
    sleep 6
fi

# 4. odom 融合
if [ "$FUSE" = "1" ]; then
    if running /odom_fusion; then
        echo "[4/6] odom 融合        已运行"
    else
        tmux kill-session -t fuse 2>/dev/null
        tmux new-session -d -s fuse "bash -lc '$SRC; python3 \$HOME/iqr/odom_fusion.py'"
        echo "[4/6] odom 融合        启动中（等待 4s）..."
        sleep 4
        if ! running /odom_fusion; then
            echo "   融合节点没起来，后面的导航会因为缺 odom->base_link 而失败"
            echo "   先单独跑 python3 ~/iqr/odom_fusion.py 看报错"
        fi
    fi
else
    echo "[4/6] odom 融合        已跳过（FUSE=0，用原厂纯激光里程计）"
fi

# 5. 定位（scan_loc：扫描对地图匹配）
#
# 必须比导航先起。map 这个坐标系是 scan_loc 发的，map_server 又在导航的
# launch 里 —— 顺序反过来就是：move_base 起来了、map 还不存在，于是刷
#
#   Timed out waiting for transform from base_link to map ...
#
# scan_loc 对 /map 是 latch 订阅，提前起就只是待命，地图一到就立刻全局
# 搜索（约 1.7s）。实测 map 加载后约 3s 就能发出 map->odom，而 move_base
# 第一次真的报超时在 map 加载后 5s，正好赶上，不再刷那条警告。
if [ "$LOC" = "amcl" ]; then
    echo "[5/6] 定位            AMCL（由导航 launch 带起）"
elif running /scan_loc; then
    echo "[5/6] 定位            已运行（scan_loc）"
else
    tmux kill-session -t loc 2>/dev/null
    tmux new-session -d -s loc "bash -lc '$SRC; python3 \$HOME/iqr/scan_loc.py'"
    echo "[5/6] 定位            启动中（待命等 /map）..."
    sleep 5
    if ! running /scan_loc; then
        echo "   scan_loc 没起来，看 tmux 会话 loc"
    fi
fi

# 6. 导航（带 map_server / move_base / 底盘节点）
if running /move_base; then
    echo "[6/6] 导航            已运行"
else
    tmux kill-session -t nav 2>/dev/null
    tmux new-session -d -s nav "bash -lc '$SRC; roslaunch ranger_bringup navigation_4wd.launch scan_topic:=/scan_filtered use_amcl:=$([ \"$LOC\" = \"amcl\" ] && echo true || echo false)'"
    echo "[6/6] 导航            启动中（等待 18s）..."
    sleep 18
fi

# map->base_link 有没有真的建立起来 —— 这是导航能不能动的总闸
# 注意别用 tf_echo 的退出码判断：它是个长驻程序，只会被 timeout 杀掉，
# 永远是 124。看输出里有没有 Translation 才作数。
if [ "$LOC" != "amcl" ] && ! timeout 4 rosrun tf tf_echo map base_link 2>/dev/null | grep -q 'Translation'; then
    echo
    echo "!! map->base_link 取不到，导航不会动"
    echo "   scan_loc 起着但没有输出 map->odom，看 tmux 会话 loc 里有没有"
    echo "   「全局定位成功」——没有就是匹配失败（地图不对/雷达没数据）"
fi

# 底盘节点是 navigation_4wd 带起来的，单独确认一次
if ! running /ranger_base_node; then
    echo
    echo "!! /ranger_base_node 没起来，底盘不通"
    echo "   看 tmux 会话 nav 的报错：tmux attach -t nav"
    echo "   常见原因：can0 掉了 / USB-CAN 没插 / bitrate 不是 500k"
fi

echo
status
echo
if [ "$LOC" = "amcl" ]; then
    echo "下一步：在 rviz 里用 [2D Pose Estimate] 给一次初始位姿"
    echo "（amcl 每次启动都从 (0,0,0) 开始，不给位姿粒子会撒错位置）"
else
    echo "定位由 scan_loc 自动完成（全图搜索），rviz 里不需要再点 2D Pose Estimate。"
    echo "如果自动定位的落点不对（tmux attach -t loc 看日志里的坐标），"
    echo "可以在 rviz 点一次 2D Pose Estimate 覆盖它。"
fi
