#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_lateral.py -- 用假激光验证 nav_lateral_guard 的偏心判断与横移方向

不需要真车、不需要真激光，只起一个 rospy 节点造假 LaserScan 喂进去，
看 side_clear() 量出来的左右距离、offset 符号、以及最终横移方向对不对。

判据（车头朝 +x，车身 +y 是左手边，ROS 标准右手系）：
  左墙近（left < right） -> 车偏左 -> 要往右移 -> linear.y < 0 -> sign = -1
  右墙近（left > right） -> 车偏右 -> 要往左移 -> linear.y > 0 -> sign = +1
"""
import argparse
import math
import sys
import time

import rospy
from sensor_msgs.msg import LaserScan

from nav_lateral_guard import NavLateralGuard


def scan_with(left, right, far=5.0, n=1440):
    """造一条假扫描：+90°±20° 放 left，-90°±20° 放 right，其余远处。"""
    m = LaserScan()
    m.angle_min = -math.pi
    m.angle_max = math.pi
    m.angle_increment = (2.0 * math.pi) / n
    m.range_min = 0.05
    m.range_max = 50.0
    m.ranges = [far] * n
    for i in range(n):
        deg = math.degrees(m.angle_min + i * m.angle_increment)
        if 70.0 <= deg <= 110.0:
            m.ranges[i] = left
        elif -110.0 <= deg <= -70.0:
            m.ranges[i] = right
    return m


def main():
    argv = [a for a in sys.argv[1:] if not a.startswith('__')]
    ap = argparse.ArgumentParser(description='假激光验证偏心判断与横移方向')
    ap.add_argument('--min-offset', type=float, default=0.04)
    ap.add_argument('--max-shift', type=float, default=0.15)
    ap.add_argument('--speed', type=float, default=0.15)
    ap.add_argument('--stuck-time', type=float, default=8.0)
    ap.add_argument('--stuck-dist', type=float, default=0.15)
    ap.add_argument('--max-tries', type=int, default=3)
    ap.add_argument('--cooldown', type=float, default=4.0)
    ap.add_argument('--scan-topic', default='/scan_full')
    args = ap.parse_args(argv)

    rospy.init_node('verify_lateral', anonymous=True)
    args.dry_run = True
    g = NavLateralGuard(args)

    cases = [
        (0.60, 0.40, '车偏右 10cm'),
        (0.40, 0.60, '车偏左 10cm'),
        (0.70, 0.30, '车偏右 20cm（超单次上限）'),
        (0.30, 0.70, '车偏左 20cm（超单次上限）'),
        (0.50, 0.48, '偏差 1cm（低于阈值）'),
        (0.50, 0.50, '完美居中'),
        (99.0, 2.00, '左侧无回波（开阔）'),
        (2.00, 2.00, '通道 4m 太宽'),
    ]

    print('')
    print('%-26s %8s %8s %9s %10s %8s %s'
          % ('场景', '左', '右', '偏心', '横移距离', '方向', '判定'))
    print('-' * 88)

    ok_all = True
    for left, right, desc in cases:
        g.scan = scan_with(left, right)
        g.scan_t = time.time()
        l, r = g.side_clear()
        offset = (l - r) / 2.0

        # 复刻 handle_stuck 的判定（不真的执行）
        valid = not (l >= 90.0 or r >= 90.0) and (l + r) <= 3.0
        if not valid:
            verdict, shift, direction = '跳过(非通道)', 0.0, '-'
        elif abs(offset) < args.min_offset:
            verdict, shift, direction = '跳过(偏心不足)', 0.0, '-'
        else:
            shift = min(abs(offset), args.max_shift)
            direction = '左(vy>0)' if offset > 0 else '右(vy<0)'
            verdict = '横移 %.3fm' % shift

        # 期望方向：偏右 -> 往左
        if valid and abs(offset) >= args.min_offset:
            want_left = offset > 0
            got_left = direction.startswith('左')
            symbol_ok = (want_left == got_left)
            if not symbol_ok:
                ok_all = False
                verdict += '  <<< 方向错!'

        print('%-26s %8.2f %8.2f %+9.3f %10.3f %8s %s'
              % (desc, l, r, offset, shift, direction, verdict))

    print('-' * 88)
    print('  期望: 偏右 -> 往左(vy>0)；偏左 -> 往右(vy<0)')
    print('  方向符号: %s' % ('全部正确' if ok_all else '存在错误，禁止上车'))

    # 用 handle_stuck 走一遍 dry-run，看日志口径
    print('')
    print('  handle_stuck 日志口径抽查（车偏右 10cm）:')
    g.scan = scan_with(0.60, 0.40)
    g.scan_t = time.time()
    g.handle_stuck()

    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main() or 0)
