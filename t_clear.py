#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_clear.py —— 实测车身四个方向的激光净距（不动车）。

用来确认 STRAIGHT_SAFE / SHIFT_CLR_MIN = 0.75 不会在正常走道上误停，
同时验证 scan 已经是 base_link 系（正前 0° 指的是车头正前）。
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import rospy  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

import mission as M  # noqa: E402


def stat(msg, theta, half=6, max_r=3.0):
    i = int(round((theta - msg.angle_min) / msg.angle_increment))
    vals = []
    for k in range(-half, half + 1):
        j = i + k
        if 0 <= j < len(msg.ranges):
            r = msg.ranges[j]
            if r == r and r < max_r:
                vals.append(r)
    if not vals:
        return None, 0
    vals.sort()
    return vals[len(vals) // 2], len(vals)


def main():
    rospy.init_node('t_clear', anonymous=True)
    msg = rospy.wait_for_message('/scan_filtered', LaserScan, 10)
    n = len(msg.ranges)
    print("scan: frame_id=%s  束数 %d  视野 %.0f°" %
          (msg.header.frame_id, n,
           math.degrees(msg.angle_max - msg.angle_min)))
    print("阈值：直行/倒车 %.2fm，横移 %.2fm，雷达盲区 %.2fm"
          % (M.STRAIGHT_SAFE, M.SHIFT_CLR_MIN, M.SCAN_BLIND))
    print("")
    print("%-10s %10s %8s %10s" % ("方向", "中位净距", "有效束", "判定"))
    print("-" * 44)

    names = [('正前 0°', 0.0), ('左 90°', math.pi / 2),
             ('正后 180°', math.pi), ('右 -90°', -math.pi / 2),
             ('左前 45°', math.pi / 4), ('右前 -45°', -math.pi / 4)]
    for label, th in names:
        med, cnt = stat(msg, th)
        if med is None:
            print("%-10s %10s %8d %10s" % (label, '无有效点', cnt, '-'))
            continue
        if th in (0.0, math.pi):
            lim = M.STRAIGHT_SAFE
        else:
            lim = M.SHIFT_CLR_MIN
        verdict = '会停车!' if med < lim else '通过'
        print("%-10s %9.2fm %8d %10s" % (label, med, cnt, verdict))

    print("")
    # 全域最近点：确认盲区真的是 0.6
    fin = [r for r in msg.ranges if r == r and r < 3.0]
    if fin:
        fin.sort()
        print("全向最近 5 个读数：%s" % ', '.join('%.2f' % r for r in fin[:5]))
        print("（都 ≥ %.2f 说明 range_min 把车身滤干净了）" % M.SCAN_BLIND)
    return 0


if __name__ == '__main__':
    sys.exit(main())
