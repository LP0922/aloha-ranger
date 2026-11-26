#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_straight_tune.py —— 直行摆头的参数扫描（离线，不需要 ROS）。

为什么要扫
----------
实车表现：直行时左右摇。把控制律线性化一下就能看出原因：

    lat'' = v * yaw'          （横向加速度 = 速度 × 角速度）
    yaw'  = K_YAW * (yaw_des - yaw)
    yaw_des = -K_LAT * lat / v  (小角度近似)

消去 yaw 得

    u'' + K_YAW * u' + K_YAW * K_LAT * u = 0,   u = lat'

阻尼比  ζ = K_YAW / (2 * sqrt(K_YAW * K_LAT)) = sqrt(K_YAW) / (2 * sqrt(K_LAT))

旧参数 K_LAT=1.2 / K_YAW=1.5 → ζ = 0.56，欠阻尼，横偏必然过零后反向
再回来，看起来就是"左右摇摆"，走多长摇多长。

这个脚本按 ζ 和"横偏过零次数"扫参数，挑一组 ζ>1、过零 0 次的。
角速度响应 τ 取 0.12 / 0.30 两档，后者模拟实车舵角执行的滞后。

用法：python3 verify_straight_tune.py
"""

import math

DT = 0.05                    # 控制周期 20Hz
YAW_DRIFT = math.radians(0.3)   # 航向常量漂移（模拟左右轮不匀）

SPEED, SLOW, CREEP = 0.16, 0.06, 0.03
TOL = 0.01

# 旧参数，对照组
OLD = dict(klat=1.2, kyaw=1.5, wmax=0.15, hmax=math.radians(6.0))


def simulate(dist, lat0, yaw0_deg, klat, kyaw, wmax, hmax, tau):
    """跑一段直行，返回振荡统计。"""
    sgn = 1.0 if dist > 0 else -1.0
    d = abs(dist)

    along, lat, yaw = 0.0, lat0, math.radians(yaw0_deg)
    w_act = 0.0
    t = 0.0
    max_lat, max_yaw, max_w = abs(lat), abs(yaw), 0.0
    prev_sign, crossings = 0, 0
    peak_pp = 0.0            # 后半程（收敛段）的横偏峰峰值

    while t < 120.0:
        remain = d - sgn * along
        if remain <= TOL:
            break
        if sgn * along > d + 0.35:
            break

        v = SPEED if remain > 0.25 else (SLOW if remain > 0.08 else CREEP)

        # ---- 与 mission.Straight.along 同一条控制律 ----
        yaw_off = math.atan2(klat * lat, max(v, 0.05))
        yaw_off = max(-hmax, min(hmax, yaw_off))
        yaw_des = -sgn * yaw_off
        w = kyaw * math.atan2(math.sin(yaw_des - yaw), math.cos(yaw_des - yaw))
        w = max(-wmax, min(wmax, w))
        max_w = max(max_w, abs(w))

        # ---- 车辆：角速度一阶滞后 + 航向漂移 ----
        w_act += (w - w_act) * (DT / (tau + DT))
        yaw += (w_act + YAW_DRIFT * sgn) * DT

        along += sgn * v * math.cos(yaw) * DT
        lat += sgn * v * math.sin(yaw) * DT

        t += DT
        max_lat = max(max_lat, abs(lat))
        max_yaw = max(max_yaw, abs(yaw))

        # 过零计数：只在明确离开中心（>3mm）时才认，避免噪声抖动误计
        if abs(lat) > 0.003:
            s = 1 if lat > 0 else -1
            if prev_sign != 0 and s != prev_sign:
                crossings += 1
            prev_sign = s

        if sgn * along > 0.6 * d:
            peak_pp = max(peak_pp, abs(lat) * 2)   # 粗略峰峰值

    return dict(cross=crossings, max_lat=max_lat, end_lat=lat,
                max_yaw=math.degrees(max_yaw), max_w=max_w, time=t,
                pp=peak_pp)


def zeta(klat, kyaw):
    return math.sqrt(kyaw) / (2.0 * math.sqrt(klat))


def run_case(klat, kyaw, wmax, hmax, tau, verbose=False):
    """三种典型场景，返回总分。"""
    cases = [
        (2.0, 0.080, 5.0),      # 大横偏 + 歪头：最恶劣
        (2.0, 0.030, 0.0),      # 中小横偏：日常跑偏
        (4.0, 0.000, 3.0),      # 长距离纯歪头：考验长期稳定性
    ]
    tot_cross = 0
    worst_lat = 0.0
    worst_pp = 0.0
    worst_time = 0.0
    worst_yaw = 0.0
    for dist, lat0, yaw0 in cases:
        r = simulate(dist, lat0, yaw0, klat, kyaw, wmax, hmax, tau)
        tot_cross += r['cross']
        worst_lat = max(worst_lat, abs(r['end_lat']))
        worst_pp = max(worst_pp, r['pp'])
        worst_time = max(worst_time, r['time'])
        worst_yaw = max(worst_yaw, r['max_yaw'])
        if verbose:
            print("      dist=%.0f lat0=%.0fcm yaw0=%.0f°  过零=%d 终点横偏=%+.1fcm "
                  "峰峰=%.1fcm 耗时=%.1fs 最大歪头=%.1f°"
                  % (dist, lat0 * 100, yaw0, r['cross'], r['end_lat'] * 100,
                     r['pp'] * 100, r['time'], r['max_yaw']))
    return dict(cross=tot_cross, end_lat=worst_lat, pp=worst_pp,
                time=worst_time, max_yaw=worst_yaw)


def main():
    taus = [0.12, 0.30]

    print("=" * 86)
    print("直行控制参数扫描 —— 目标：横偏过零 0 次（不摇），终点误差 <2cm")
    print("=" * 86)
    print("阻尼比 ζ = sqrt(K_YAW) / (2*sqrt(K_LAT))，ζ>1 不超调，ζ>1.2 才留够余量")
    print("")

    for tau in taus:
        print("-" * 86)
        print("角速度响应 τ = %.2fs%s" % (tau, "（实车舵角滞后）" if tau > 0.2 else ""))
        print("%-6s %-6s %6s | %7s %9s %9s %8s" %
              ("K_LAT", "K_YAW", "ζ", "过零", "终点横偏", "收敛段峰峰", "耗时"))
        print("-" * 86)
        rows = []
        for klat in (0.30, 0.40, 0.50, 0.60, 0.80, 1.00, 1.20):
            for kyaw in (1.5, 2.0, 2.4, 2.8, 3.2):
                r = run_case(klat, kyaw, 0.15, math.radians(6.0), tau)
                rows.append((r['cross'], r['pp'], klat, kyaw, r))
        rows.sort(key=lambda x: (x[0], x[1]))
        for cross, pp, klat, kyaw, r in rows[:9]:
            print("%-6.2f %-6.2f %6.2f | %7d %8.1fcm %8.1fcm %7.1fs  max歪头 %.1f°"
                  % (klat, kyaw, zeta(klat, kyaw), cross,
                     abs(r['end_lat']) * 100, r['pp'] * 100, r['time'], r['max_yaw']))
        print("")

    # ---- 新旧对比 ----
    print("=" * 86)
    print("新旧对比（最恶劣场景：直行 2.0m，初始横偏 8cm、歪 5°）")
    print("=" * 86)
    for tau in taus:
        print("  τ=%.2fs" % tau)
        print("    旧参数 K_LAT=1.2 K_YAW=1.5（ζ=%.2f）:" % zeta(1.2, 1.5))
        simulate(2.0, 0.08, 5.0, 1.2, 1.5, 0.15, math.radians(6.0), tau)
        print("      " + "  " + "过零 %d 次" % simulate(2.0, 0.08, 5.0, 1.2, 1.5, 0.15,
                                                    math.radians(6.0), tau)['cross'])
        print("    新参数 K_LAT=0.5 K_YAW=2.6（ζ=%.2f）:" % zeta(0.5, 2.6))
        r = simulate(2.0, 0.08, 5.0, 0.5, 2.6, 0.15, math.radians(6.0), tau)
        print("      过零 %d 次，终点横偏 %+.1fcm，最大歪头 %.1f°，耗时 %.1fs"
              % (r['cross'], r['end_lat'] * 100, r['max_yaw'], r['time']))
        print("")

    # ---- 新旧轨迹逐拍对比 ----
    print("=" * 86)
    print("轨迹逐拍对比（τ=0.30，初始横偏 8cm、歪 5°）")
    print("=" * 86)
    for name, klat, kyaw in (("旧", 1.2, 1.5), ("新", 0.5, 2.6)):
        along, lat, yaw = 0.0, 0.08, math.radians(5.0)
        w_act = 0.0
        line = []
        while along < 2.0 - TOL:
            remain = 2.0 - along
            v = SPEED if remain > 0.25 else (SLOW if remain > 0.08 else CREEP)
            yaw_off = math.atan2(klat * lat, max(v, 0.05))
            yaw_off = max(-math.radians(6.0), min(math.radians(6.0), yaw_off))
            w = kyaw * math.atan2(math.sin(-yaw_off - yaw), math.cos(-yaw_off - yaw))
            w = max(-0.15, min(0.15, w))
            w_act += (w - w_act) * (DT / (0.30 + DT))
            yaw += (w_act + YAW_DRIFT) * DT
            along += v * math.cos(yaw) * DT
            lat += v * math.sin(yaw) * DT
            line.append("%5.2fm %+6.1fcm %+5.1f°" % (along, lat * 100,
                                                     math.degrees(yaw)))
        print("  %s参数（ζ=%.2f）：" % (name, zeta(klat, kyaw)))
        for i in range(0, len(line), 5):
            print("     " + "   ".join(line[i:i + 3]))
        print("")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
