#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_fresh.py —— 在实车环境验证"map 位姿新鲜度"这个判据（不动车）。

直行闭环现在盯着 map 位姿的 tf stamp：连续 STRAIGHT_FB_TIMEOUT 秒不变
就判定 scan_loc 挂了，停车。这个脚本采集 8 秒，看：

    1. stamp 是不是一直递增（不递增 = 判据会误触发）
    2. 相邻两帧间隔（决定 0.6s 阈值合不合适）
    3. 位姿的更新延迟（stamp 到本地收到的时间差）
    4. 静止时位姿抖多少（决定要不要再加滤波）

用法：python3 t_fresh.py
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import rospy  # noqa: E402
import mission as M  # noqa: E402


def main():
    rospy.init_node('t_fresh', anonymous=True)
    src = M.PoseSource('map')

    print("等 map -> base_link ...")
    p = src.wait(15.0)
    if p is None:
        print("拿不到 map 位姿，先确认 scan_loc 在跑")
        return 1
    print("就绪：(%.2f, %.2f, %.1f°)" % (p[0], p[1],
                                         __import__('math').degrees(p[2])))
    print("")
    print("%8s %14s %10s %10s %9s %9s" %
          ("t", "stamp", "Δstamp", "延迟ms", "x/y 抖动", "yaw 抖动"))

    t0 = time.time()
    prev_stamp = None
    prev_xy = None
    prev_yaw = None
    gaps = []
    lags = []
    dxs = []
    dys = []
    dyaws = []
    stalls = 0
    n = 0

    while time.time() - t0 < 8.0 and not rospy.is_shutdown():
        ps = src.get_stamped(0.1)
        if ps is None:
            rospy.sleep(0.02)
            continue
        n += 1
        now = time.time()
        lag = (now - ps[3]) * 1000

        gap_s = '%9s' % '-'
        if prev_stamp is not None:
            g = ps[3] - prev_stamp
            gaps.append(g)
            gap_s = '%9.3f' % g
            if g <= 1e-9:
                stalls += 1
        if prev_xy is not None:
            d = ((ps[0] - prev_xy[0]) ** 2 + (ps[1] - prev_xy[1]) ** 2) ** 0.5
            dxs.append(d)
            dyaws.append(abs(ps[2] - prev_yaw))
        lags.append(lag)

        if n % 4 == 1:
            jit = ('%.0fmm' % (dxs[-1] * 1000)) if dxs else '-'
            jy = ('%.2f°' % __import__('math').degrees(dyaws[-1])) if dyaws else '-'
            print("%8.2f %14.3f %10s %10.0f %9s %9s" %
                  (now - t0, ps[3], gap_s, lag, jit, jy))

        prev_stamp, prev_xy, prev_yaw = ps[3], (ps[0], ps[1]), ps[2]
        rospy.sleep(0.02)

    print("")
    print("---- 统计（%d 次采样）----" % n)
    if gaps:
        gaps_sorted = sorted(gaps)
        print("stamp 递增：%s（重复 %d 次）" %
              ('是' if stalls == 0 else '有重复', stalls))
        print("相邻间隔：中位 %.0fms  p90 %.0fms  最大 %.0fms" %
              (gaps_sorted[len(gaps_sorted) // 2] * 1000,
               gaps_sorted[int(len(gaps_sorted) * 0.9) - 1] * 1000,
               gaps_sorted[-1] * 1000))
    if lags:
        lags_sorted = sorted(lags)
        print("位姿延迟：中位 %.0fms  p90 %.0fms  最大 %.0fms" %
              (lags_sorted[len(lags_sorted) // 2],
               lags_sorted[int(len(lags_sorted) * 0.9) - 1], lags_sorted[-1]))
    if dxs:
        m = sum(dxs) / len(dxs)
        mx = max(dxs)
        ymax = max(dyaws)
        print("静止抖动：位移均值 %.0fmm 最大 %.0fmm | 航向最大 %.2f°" %
              (m * 1000, mx * 1000, __import__('math').degrees(ymax)))

    print("")
    print("结论对照：STRAIGHT_FB_TIMEOUT = %.1fs" % M.STRAIGHT_FB_TIMEOUT)
    if gaps:
        worst = max(gaps) * 1000
        need = worst * 4
        print("  最长一帧 %.0fms，阈值留 4 倍余量需要 ≥%.0fms —— %s" %
              (worst, need, '够' if M.STRAIGHT_FB_TIMEOUT * 1000 >= need
               else '偏紧，考虑放宽'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
