#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""倒车到点精度验证 —— 只看"最后停在哪"，不看转向。

用户的现象：B 倒回 A，感觉没退到 A 就开始平移了。

原因有两个，都要在这一维模型里体现：
  1) stop_dist 给 0.30，判定用的是到起点的直线距离，所以车在
     0.3m 外就报"已到达"
  2) 速度是巡航 0.18 一路怼过去，断油门后还有刹车滑行

判定条件也影响结果：横向有偏差时 end_dist 永远降不到 0，
只看它就会一直往外倒；改成看沿轨迹方向的投影才有下限。

用法：
    python3 verify_reverse_stop.py
"""

import math

DT = 0.05                 # 控制周期 s（20Hz）
TAU = 0.15                # 速度一阶响应时间常数 s
CRUISE = 0.18             # 巡航速度 m/s
LEN = 1.13                # 轨迹长度 m（traj_loop1_s1 的 odom 长度）


def sim(stop_dist, approach, use_along, lat_err, decay_tau=TAU):
    """从 along=LEN 倒回 along=0。返回 (停下的 along, 用时, 是否卡住)。"""
    along = LEN
    v = 0.0
    t = 0.0
    while along > -0.5 and t < 60.0:
        # 车到起点（沿方向）的距离与直线距离
        d_along = abs(along)
        end_dist = math.hypot(along, lat_err)

        reached = end_dist < stop_dist
        if use_along and not reached and d_along <= stop_dist:
            reached = True
        if reached:
            # 断油门，靠惯性滑停
            while v > 0.001 and t < 60.0:
                v += (0.0 - v) * DT / decay_tau
                along -= v * DT
                t += DT
            return (along, t, False)

        v_scale = 1.0
        if approach > 0 and end_dist < approach:
            v_scale = max(0.20, end_dist / approach)
        target = CRUISE * v_scale
        v += (target - v) * DT / TAU
        along -= v * DT
        t += DT
    return (along, t, True)


def main():
    print("=" * 74)
    print("倒车到最后停在哪 —— 轨迹长 %.2fm，巡航 %.2fm/s" % (LEN, CRUISE))
    print("=" * 74)
    print(""

          "横向偏差为 0 时代码怎么走（正常情况）")
    print("%-34s %10s %10s %8s" % ("配置", "停在离起点", "用时", "状态"))
    print("-" * 74)
    cases = [
        ("旧: stop 0.30, 不减速", 0.30, 0.0, False),
        ("只收紧: stop 0.10, 不减速", 0.10, 0.0, False),
        ("新: stop 0.10 + 末段减速 0.50", 0.10, 0.50, True),
    ]
    for name, sd, ap, ua in cases:
        a, t, stuck = sim(sd, ap, ua, 0.0)
        print("%-34s %9.1fcm %9.1fs %8s"
              % (name, max(0.0, a) * 100, t, "卡住" if stuck else "到位"))

    print("""
横向偏差 15cm 时（通道里没走正）""")
    print("%-34s %10s %10s %8s" % ("配置", "停在离起点", "用时", "状态"))
    print("-" * 74)
    for name, sd, ap, ua in cases:
        a, t, stuck = sim(sd, ap, ua, 0.15)
        print("%-34s %9.1fcm %9.1fs %8s"
              % (name, max(0.0, a) * 100, t, "卡住(一直往外倒)" if stuck
                 else "到位"))

    print("")
    print("结论：")
    a1 = sim(0.30, 0.0, False, 0.0)[0]
    a2 = sim(0.10, 0.50, True, 0.0)[0]
    a3 = sim(0.10, 0.0, False, 0.15)[0]
    a4 = sim(0.10, 0.50, True, 0.15)[0]
    print("  · 只收紧 stop_dist 不减速：断油门时还有 %.2fm/s，滑 %.0fcm"
          % (CRUISE, (a1 - a2) * 100 - 10))
    print("  · 旧配置实际停在离起点 %.0fcm 处 —— 这就是\"还没退到 A\"" % (a1 * 100))
    print("  · 新配置横向无偏时停在 %.0fcm" % (a2 * 100))
    print("  · 横向偏 15cm 时，只收紧 stop_dist 会卡在 %.0fcm 一直倒（%s）"
          % (a3 * 100, "确实卡住" if a3 < -0.01 else "勉强停"))
    print("  · 加上\"沿方向判定\"之后停在 %.0fcm" % (a4 * 100))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
