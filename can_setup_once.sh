#!/bin/bash
# can_setup_once.sh - 一次性把 can0 做成开机自启，之后就不用 sudo 了
#
# 背景：
#   `ip link set can0 up` 需要 root（CAP_NET_ADMIN），而 agilex 用户没有免密
#   sudo。所以每次重启/拔插 USB-CAN 之后，都得人工输密码跑一次
#   setup_can2usb.bash —— 这一步 AI 和定时脚本都替不了你。
#
# 这个脚本只需要 sudo 一次，之后：
#   - 开机自动把 can0 拉起来（systemd 服务）
#   - USB-CAN 拔了再插也会自动拉起（udev 规则）
#   - robot_up.sh 第 0 步永远是绿的
#
# 用法：
#   sudo bash ~/iqr/can_setup_once.sh
#
# 卸载：
#   sudo systemctl disable --now can0-up.service
#   sudo rm -f /etc/systemd/system/can0-up.service /etc/udev/rules.d/99-can0-up.rules
#   sudo systemctl daemon-reload && sudo udevadm control --reload-rules

set -u

if [ "$(id -u)" != "0" ]; then
    echo "要以 root 跑：sudo bash $0"
    exit 1
fi

BITRATE=${BITRATE:-500000}

echo "=== 1. 写 systemd 服务 ==="
cat > /etc/systemd/system/can0-up.service << EOF
[Unit]
Description=Bring up can0 for Ranger chassis (${BITRATE} bps)
After=network-pre.target
Before=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
# gs_usb 是 candleLight/canable 的内核驱动；已加载时 modprobe 直接返回 0
ExecStartPre=/sbin/modprobe gs_usb
# 刚开机时 can0 可能还没被内核枚举出来，最多等 15 秒
ExecStartPre=/bin/sh -c 'for i in \$(seq 1 30); do ip link show can0 >/dev/null 2>&1 && exit 0; sleep 0.5; done; echo "can0 一直没出现"; exit 1'
ExecStart=/sbin/ip link set can0 up type can bitrate ${BITRATE}
ExecStop=/sbin/ip link set can0 down

[Install]
WantedBy=multi-user.target
EOF
echo "  /etc/systemd/system/can0-up.service"

echo "=== 2. 写 udev 规则（拔插自动拉起）==="
cat > /etc/udev/rules.d/99-can0-up.rules << 'EOF'
# can0 出现时让 systemd 拉一次，覆盖「先开机后插线」的情况
ACTION=="add", SUBSYSTEM=="net", KERNEL=="can0", TAG+="systemd", ENV{SYSTEMD_WANTS}="can0-up.service"
EOF
echo "  /etc/udev/rules.d/99-can0-up.rules"

echo "=== 3. 生效 ==="
udevadm control --reload-rules
systemctl daemon-reload
systemctl enable can0-up.service 2>&1 | sed 's/^/  /'
systemctl restart can0-up.service
sleep 1

echo "=== 4. 验证 ==="
if ip link show can0 2>/dev/null | grep -q "state UP"; then
    BR=$(ip -details link show can0 | grep -o 'bitrate [0-9]*' | head -1)
    echo "  can0 已 UP（${BR#bitrate } bps）"
else
    echo "  !! can0 还是 DOWN，看日志：journalctl -u can0-up -n 30 --no-pager"
    exit 1
fi

systemctl is-enabled can0-up.service >/dev/null 2>&1 \
    && echo "  开机自启：已启用" \
    || echo "  !! 开机自启没启用成功"

echo
echo "完成。以后重启或拔插 USB-CAN 都会自动拉起，不用再输密码。"
echo "想手动拉一次：sudo systemctl restart can0-up"
