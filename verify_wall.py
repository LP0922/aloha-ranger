#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_wall.py -- 离线验证倒车时的"侧向居中闭环"（不需要 ROS）

场景: 1.0m 宽通道，车身 0.8m，单边净距只有 10cm。
      车倒着退时带一个初始横向偏移，看闭环能不能把它拉回中间。

要验证的符号关系（这是最容易写错的地方）:
    车偏左(y>0)  ->  左侧墙距变小 -> e_lat=(左-右)/2 < 0
    要往右拉     ->  倒车时车尾右甩 -> 车头左转 -> w > 0
    所以 w += -K * e_lat 在 e_lat<0 时给出正的 w      <-- 正确
    如果写成 w += +K * e_lat，车会越偏越远，几秒内撞墙。

跑法: python3 verify_wall.py
"""

import math

V = -0.18          # 倒车线速度（负值）
DT = 0.02          # 50Hz，比实车 20Hz 更细，结论偏乐观但趋势一致
CORRIDOR = 1.0     # 通道宽
HALF_CAR = 0.40    # 车身半宽
CLEAR = (CORRIDOR - 2 * HALF_CAR) / 2.0   # 居中时单边净距 = 0.10


def run(k_wall, y0, yaw0=0.0, T=6.0, yaw_damp=0.0, V=V):
    """跑 T 秒，返回 (轨迹, 最大|y|, 撞墙时刻或 None, 最终y)。

    V<0 倒车，V>0 正向。侧向闭环的符号随行进方向自动翻转，
    和 retrace.py 里的 `w += d * wall_gain * e_lat` 是同一套。
    """
    d = 1.0 if V > 0 else -1.0
    y, yaw = y0, yaw0
    t = 0.0
    path = [(y, yaw)]
    max_y = abs(y)
    hit = None

    while t < T:
        # 激光量到的左右墙距（墙在 ±CORRIDOR/2）
        d_left = CORRIDOR / 2.0 - y
        d_right = CORRIDOR / 2.0 + y
        e_lat = (d_left - d_right) / 2.0        # = -y

        w = d * k_wall * e_lat + yaw_damp * yaw

        # 运动学：车头朝 +x，v 的符号由 V 决定
        y += V * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
        path.append((y, yaw))

        if abs(y) > max_y:
            max_y = abs(y)
        # 车身侧面碰墙
        if abs(y) + HALF_CAR >= CORRIDOR / 2.0:
            hit = t
            break

    return path, max_y, hit, y


def main():
    print("通道 %.1fm, 车身 %.1fm, 居中净距 %.2fm/侧" % (CORRIDOR, 2 * HALF_CAR, CLEAR))
    print("初始横向偏移 8cm（净距只剩 2cm，最严苛的起点）")
    print()
    print("%8s %10s %12s %10s %8s" % ("K_wall", "最大偏移", "最终偏移", "是否撞墙", "结论"))
    print("-" * 54)

    ok = []
    for k in (0.0, 0.4, 0.8, 1.2, 1.5, 2.0, 3.0, 4.0):
        path, max_y, hit, y_end = run(k, 0.08)
        if hit is not None:
            res = "撞墙 @%.1fs" % hit
            verdict = "失败"
        else:
            res = "未撞"
            verdict = "收敛" if abs(y_end) < 0.02 else "未收敛"
            if verdict == "收敛":
                ok.append((k, max_y, abs(y_end)))
        print("%8.1f %9.3fm %11.3fm %12s %8s" %
              (k, max_y, y_end, res, verdict))

    print()
    if ok:
        ok.sort(key=lambda x: (x[1], x[2]))
        print("最优增益: K_wall=%.1f  (峰值偏移 %.3fm, 末端 %.3fm)"
              % (ok[0][0], ok[0][1], ok[0][2]))
        if ok[0][0] != 1.5:
            print("注意: 默认参数是 1.5，实测/仿真偏差明显的话按上面调。")
    else:
        print("没有任何增益能收敛，检查符号！")

    print()
    print("--- 对照：不做居中（K=0），只是偏着退 ---")
    path, max_y, hit, y_end = run(0.0, 0.08)
    if hit:
        print("  直接撞墙，用时 %.1fs。这就是纯轨迹复现在 1m 通道里的下场。" % hit)

    print()
    print("--- 朝向初始偏 5°  同时偏 8cm（更真实的起始状态）---")
    print("%8s %10s %12s" % ("K_wall", "最大偏移", "是否撞墙"))
    print("-" * 34)
    for k in (1.5, 2.0, 3.0):
        path, max_y, hit, y_end = run(k, 0.08, yaw0=math.radians(5))
        print("%8.1f %9.3fm %12s" %
              (k, max_y, ("撞墙 @%.1fs" % hit) if hit else "未撞(末端%+.3fm)" % y_end))

    print()
    print("=== 正向（V=+0.18）侧向居中，符号是否也正确 ===")
    print("%8s %8s %10s %12s" % ("K_wall", "阻尼", "最大偏移", "结论"))
    print("-" * 44)
    for k in (1.0, 1.5, 2.0):
        for dp in (0.0, -0.5, -0.9):
            path, mx, hit, ye = run(k, 0.08, T=12.0, yaw_damp=dp, V=0.18)
            if hit is not None:
                verdict = "撞墙 @%.1fs" % hit
            elif abs(ye) < 0.02:
                verdict = "收敛"
            else:
                verdict = "摆动(末%+.3f)" % ye
            print("%8.1f %8.1f %9.3fm %12s" % (k, dp, mx, verdict))

    print()
    print("=== 正向 30 秒长跑（5.4m），看会不会越走越偏 ===")
    for k, dp in ((2.0, -0.9), (2.0, -0.5), (1.5, -0.9)):
        path, mx, hit, ye = run(k, 0.08, T=30.0, yaw_damp=dp, V=0.18)
        tail = [abs(p[0]) for p in path[int(len(path) * 0.8):]]
        print("K=%.1f 阻尼%+.1f | 峰值 %.3f | 末端 %+.3f | 末段极值 %.3f | %s"
              % (k, dp, mx, ye, max(tail), "撞墙" if hit else "稳定"))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
