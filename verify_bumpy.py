#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_bumpy.py —— 颠簸工况下的直行纠偏验证（离线，不需要 ROS）。

verify_rect.py 跑的是"理想无扰动"，横偏能收敛到 0。现场不是这样：
地面接缝、石子、板材拼缝会给车体一个瞬时侧向冲击，车头被颠歪一点，
然后又颠歪一点。这个脚本专测"颠完还回不回得来"。

扰动模型（都是随机的，多跑几遍看统计）：
    · 侧向冲击：平均每 0.4~1.0m 一次，给车头一个 ±(0.3~2.0)° 的突跳
    · 轮子打滑：横向位置被推 ±0.5~1.5cm（低速碾过接缝时常见）
    · 测量噪声：odom 的 yaw 有 0.4° 白噪声、横向有 8mm 白噪声

对比两种反馈源：
    odom —— 现在用的。打滑和颠簸都会污染它。
    map  —— scan_loc 每帧对地图重新配准，是"真值"。

用法：python3 verify_bumpy.py [--runs 20]
"""

import argparse
import math
import random
import sys

sys.path.insert(0, '.')
import mission as M

DT = 0.05
TAU = 0.12


def run_once(dist, lat0, yaw0_deg, src, seed,
             bump_gain=1.0, slip=True, hz=20.0, jump_p=0.0, jump_amp=0.10):
    """跑一段，返回统计。src 是 'odom' 或 'map'。

    src='odom' 时，控制器看到的是被污染的量（打滑 + 噪声）；
    src='map'  时，控制器看到真值（只有 1cm 级量化噪声，模拟激光配准精度）。

    hz      反馈刷新率。map 实际只有 10Hz，两个控制周期才更新一次。
    jump_p  每帧发生"配准跳变"的概率（模拟低分帧解错）。
    jump_amp 跳变幅度上限 m。
    """
    rnd = random.Random(seed)
    # 10Hz 时反馈保持两个控制周期
    hold = max(1, int(round(20.0 / hz)))
    cached = None
    cache_tick = 0
    tick = 0
    sgn = 1.0 if dist > 0 else -1.0
    d = abs(dist)

    # 真值
    along, lat, yaw = 0.0, lat0, math.radians(yaw0_deg)
    # odom 认为的位置（会漂、会被打滑带偏）
    o_along, o_lat, o_yaw = along, lat, yaw

    w_act = 0.0
    w_f = 0.0
    w_last = 0.0
    chatter = 0.0
    max_yaw = abs(yaw)
    max_w = 0.0
    t = 0.0
    done = False

    # 下一个颠簸事件的距离
    next_bump = rnd.uniform(0.4, 1.0) / bump_gain
    traveled = 0.0

    while t < 180.0:
        progress = sgn * along
        remain = d - progress
        if remain <= M.STRAIGHT_TOL:
            done = True
            break
        if progress > d + 0.35:
            break

        if remain > 0.25:
            v = M.STRAIGHT_SPEED
        elif remain > 0.08:
            v = M.STRAIGHT_SLOW
        else:
            v = M.STRAIGHT_CREEP

        # ---- 控制器看到的量 ----
        if src == 'odom':
            m_lat = o_lat + rnd.gauss(0.0, 0.008)
            m_yaw = o_yaw + math.radians(rnd.gauss(0.0, 0.4))
        else:
            # 真实 map 反馈是 10Hz 的：hold 个周期才换一次值
            if cached is None or tick - cache_tick >= hold:
                jl = jy = 0.0
                if jump_p > 0 and rnd.random() < jump_p:
                    # 偶发解错：位置跳一大截、朝向也带歪
                    jl = rnd.choice((-1, 1)) * rnd.uniform(0.03, jump_amp)
                    jy = math.radians(rnd.choice((-1, 1)) * rnd.uniform(0.5, 3.0))
                cached = (lat + rnd.gauss(0.0, 0.010) + jl,
                          yaw + math.radians(rnd.gauss(0.0, 0.30)) + jy)
                cache_tick = tick
            m_lat, m_yaw = cached
        tick += 1

        # ---- 控制律（和 mission.Straight.along 一致）----
        yaw_off = math.atan2(M.STRAIGHT_LAT_K * m_lat, max(v, 0.05))
        yaw_off = max(-M.STRAIGHT_HEAD_MAX, min(M.STRAIGHT_HEAD_MAX, yaw_off))
        if remain < M.STRAIGHT_HEAD_TAPER:
            yaw_off *= max(0.0, remain) / M.STRAIGHT_HEAD_TAPER
        yaw_des = -sgn * yaw_off
        w_cmd = M.STRAIGHT_YAW_K * M.wrap_pi(yaw_des - m_yaw)
        w_cmd = max(-M.STRAIGHT_W_MAX, min(M.STRAIGHT_W_MAX, w_cmd))
        max_w = max(max_w, abs(w_cmd))
        chatter += abs(w_cmd - w_last)
        w_last = w_cmd

        w_f += M.STRAIGHT_W_FILTER * (w_cmd - w_f)
        w_act += (w_f - w_act) * (DT / (TAU + DT))

        # ---- 真值演化 ----
        yaw += w_act * DT
        along += sgn * v * math.cos(yaw) * DT
        lat += sgn * v * math.sin(yaw) * DT

        # ---- 颠簸：路面上突然来一下 ----
        traveled += v * DT
        if traveled >= next_bump:
            traveled = 0.0
            next_bump = rnd.uniform(0.4, 1.0) / bump_gain
            # 车头被颠歪（瞬时，不给控制器反应时间）
            yaw += math.radians(rnd.gauss(0.0, 0.7) * bump_gain)
            if slip:
                # 四轮四转碾过接缝，车身被横着推一下
                lat += rnd.gauss(0.0, 0.010) * bump_gain
                # 这段位移 odom 一定记错（轮子空转），map 会看到真实变化
                o_lat += rnd.gauss(0.0, 0.004) * bump_gain
                o_yaw += math.radians(rnd.gauss(0.0, 0.15) * bump_gain)

        # ---- odom 的自身漂移（轮速不匀，0.3°/s）----
        o_yaw += math.radians(0.3) * sgn * DT
        o_along += sgn * v * math.cos(o_yaw) * DT
        o_lat += sgn * v * math.sin(o_yaw) * DT

        t += DT
        max_yaw = max(max_yaw, abs(yaw))

    return {
        'done': done, 'time': t, 'max_w': max_w, 'max_yaw': math.degrees(max_yaw),
        'end_lat': lat, 'end_yaw': math.degrees(yaw), 'chatter': chatter,
        'progress': sgn * along,
    }


def summarize(rows):
    n = len(rows)
    ok = sum(1 for r in rows if r['done'])
    return {
        'n': n, 'ok': ok,
        'end_lat': sum(abs(r['end_lat']) for r in rows) / n * 100,
        'p90_lat': sorted(abs(r['end_lat']) for r in rows)[int(n * 0.9) - 1] * 100,
        'worst_lat': max(abs(r['end_lat']) for r in rows) * 100,
        'end_yaw': sum(abs(r['end_yaw']) for r in rows) / n,
        'p90_yaw': sorted(abs(r['end_yaw']) for r in rows)[int(n * 0.9) - 1],
        'worst_yaw': max(abs(r['end_yaw']) for r in rows),
        'max_yaw': sum(r['max_yaw'] for r in rows) / n,
        'worst_swing': max(r['max_yaw'] for r in rows),
        'chatter': sum(r['chatter'] for r in rows) / n,
    }


CASES = [
    ('直行 2.0m 正对', 2.0, 0.0, 0.0),
    ('直行 2.5m 偏 5cm', 2.5, 0.05, 0.0),
    ('直行 1.6m 歪 2°', 1.6, 0.0, 2.0),
    ('后退 1.5m 偏 4cm', -1.5, 0.04, 0.0),
    ('后退 1.6m 正对', -1.6, 0.0, 0.0),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=20)
    args = ap.parse_args()

    print("=" * 88)
    print("颠簸工况直行纠偏验证（每场景 %d 次随机颠簸）" % args.runs)
    print("=" * 88)
    print("控制口径：K_LAT=%.2f  K_YAW=%.2f  W_MAX=%.2f rad/s  低通=%.2f"
          % (M.STRAIGHT_LAT_K, M.STRAIGHT_YAW_K,
             M.STRAIGHT_W_MAX, M.STRAIGHT_W_FILTER))
    print("")

    for tag, kw in (('map 20Hz 理想', dict(src='map', hz=20.0)),
                    ('map 10Hz 真实', dict(src='map', hz=10.0)),
                    ('map 10Hz + 偶发跳变', dict(src='map', hz=10.0,
                                                jump_p=0.01))):
        print("【反馈源 = %s】" % tag)
        print("%-22s %6s %9s %9s %9s %9s %8s" %
              ("场景", "到位", "终点横偏", "p90横偏", "最差横偏",
               "终点歪头", "最大歪头"))
        print("-" * 88)
        allw = 0.0
        for label, dist, lat0, yaw0 in CASES:
            rows = [run_once(dist, lat0, yaw0, seed=i * 7919 + 13, **kw)
                    for i in range(args.runs)]
            s = summarize(rows)
            allw = max(allw, s['worst_lat'])
            print("%-22s %5d/%d %8.1fcm %8.1fcm %8.1fcm %8.1f° %7.1f°" %
                  (label, s['ok'], s['n'], s['end_lat'], s['p90_lat'],
                   s['worst_lat'], s['end_yaw'], s['worst_swing']))
        print("-" * 88)
        print("最差终点横偏 %.1fcm" % allw)
        print("")

    return 0


if __name__ == '__main__':
    sys.exit(main())
