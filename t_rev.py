#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""倒车起步"先大幅度拐角"的量化仿真（不动车）。

现场（16:45:56 那次 B->A）：
    后退 1.509m（轴向 -149°，反馈 map）
    后退 起步离线 2.2cm，本段会往线上收
    后退完成：1.494/1.509m，横向偏 +0.005m（峰值 3.9cm），
             朝向偏 +0.3°（过程中最大纠偏角 7.2°）

用户："车辆都先大幅度拐角，再往后倒车，这种 V 行为很危险。"

三个怀疑点，都在这里算：

1. 横偏 -> 转头角放大太狠：lat=2.2cm 时
   yaw_off = atan(0.6*0.022/0.12) = 6.3°，直接被 clamp 到 6°。
   车刚松手就要求摆 6°。
2. 底盘把 (v, w) 翻译成舵角：r = |v|/|w|，
   phi = atan((L/2)/(sqrt(r^2+(L/2)^2) - T/2))，再转一次内轮角。
   **同一个 w，v 越小舵角越大**。v=0.16/w=0.20 -> 中央 20°、可见内轮 26°；
   v=0.03(爬行)/w=0.10 -> 中央顶到 27.4°、可见内轮 40°。
3. 更糟：r < min_turn_radius(0.4764) 时驱动切 SPINNING，线速度被丢掉，
   车不走了原地转。爬行时 |w| > 0.03/0.4764 = 0.063 就触发，而 W_END=0.10。

跑法：python3 t_rev.py [--dist 1.50]
"""

import math
import random
import re
import sys

# ---------------------------------------------------------------- 底盘
# ranger mini 3.0 -> RangerMiniV2Params（见 ranger_params.hpp）
WHEELBASE = 0.494
TRACK = 0.364
STEER_MAX = 0.4782          # max_steer_angle_central, 27.4°
MIN_TURN_R = 0.4764         # 小于这个半径底盘切 SPINNING（原地转）
STEER_TAU = 0.18            # 舵角/角速度响应一阶时间常数（估）
DT = 0.05                   # 20Hz


def load_consts(path='mission.py'):
    """从 mission.py 里抠参数，避免仿真和实车两套数。"""
    src = open(path, encoding='utf-8').read()
    names = ['STRAIGHT_SPEED', 'STRAIGHT_SLOW', 'STRAIGHT_CREEP',
             'STRAIGHT_LAT_K', 'STRAIGHT_YAW_K', 'STRAIGHT_W_MAX',
             'STRAIGHT_W_END', 'STRAIGHT_W_DEAD', 'STRAIGHT_W_FILTER',
             'STRAIGHT_LAT_FILTER', 'STRAIGHT_HEAD_MAX', 'STRAIGHT_V_REF',
             'STRAIGHT_HEAD_TAPER', 'STRAIGHT_TAPER_FLOOR', 'STRAIGHT_TOL',
             'STRAIGHT_SOFT_DIST']
    out = {}
    for n in names:
        m = re.search(r'^%s\s*=\s*([^\n#]+)' % n, src, re.M)
        if not m:
            out[n] = 0.0
            continue
        try:
            out[n] = float(eval(m.group(1).strip(), {'math': math}))
        except Exception:
            out[n] = 0.0
    return out


C = load_consts()


# ---------------------------------------------------------------- 驱动模型
def central_to_inner(angle):
    """复刻 ConvertCentralAngleToInner —— 驱动会把算出来的角再转一次。"""
    phi = abs(angle)
    den = WHEELBASE * math.cos(phi) - TRACK * math.sin(phi)
    if den <= 1e-6:
        return math.copysign(math.pi / 2.0, angle)
    return math.copysign(math.atan(WHEELBASE * math.sin(phi) / den), angle)


def driver_steer(v, w):
    """复刻 CalculateSteeringAngle + 双一次转换。返回 (可见内轮角, r, 自转?)。"""
    lin, ang = abs(v), abs(w)
    if lin < 1e-9 or ang < 1e-9:
        return 0.0, 1e9, False
    r = lin / ang
    if r < MIN_TURN_R:
        return 0.0, r, True          # 底盘切 SPINNING，线速度被丢掉
    k = 1.0 if w * v >= 0 else -1.0
    x = math.hypot(r, WHEELBASE / 2.0)
    phi = math.atan((WHEELBASE / 2.0) / (x - TRACK / 2.0))
    phi = max(-STEER_MAX, min(STEER_MAX, phi))
    return k * central_to_inner(phi), r, False


def w_cap_for_steer(v, steer_max):
    """给定舵角上限反解允许的 |w|（tan(phi)=a/(sqrt(r^2+a^2)-T/2) 反解 r）。"""
    a = WHEELBASE / 2.0
    k = a / math.tan(steer_max) + TRACK / 2.0
    r2 = k * k - a * a
    if r2 <= 0:
        return 0.0
    return abs(v) / math.sqrt(r2)


def simulate(dist=-1.50, lat0=0.022, yaw_dev=math.radians(0.9),
             soft=0.0, spin_guard=False, noise=0.010, seed=5,
             steer_cap=None):
    """按 along() 的真实控制律跑一遍，返回轨迹与指标。

    dist<0 是倒车。lat0 / yaw_dev 是起步时相对轴线的横偏与车头偏差。
    soft>0 打开"起步软放"（前 soft 米内按行程放开横偏修正）。
    steer_cap 是舵角上限（中央角），None=不限制。
    spin_guard=True 时限制 |w| <= |v|/MIN_TURN_R，不让底盘切自转。
    """
    rnd = random.Random(seed)
    d = abs(dist)
    sgn = 1.0 if dist > 0 else -1.0
    ax = 0.0

    x = 0.0
    y = lat0                          # 横偏就在 y 上（ax=0 时）
    yaw = ax + yaw_dev
    w_act = 0.0
    w_f = 0.0
    lat_f = None
    t = 0.0
    path = [(x, y, yaw)]

    max_phi = 0.0
    max_phi_early = 0.0
    spin_t = 0.0
    max_lat = abs(lat0)
    max_head = 0.0

    while t < 60.0:
        # ---------------- 量测（map，带噪声） ----------------
        y_m = y + rnd.gauss(0.0, noise)
        yaw_m = yaw + rnd.gauss(0.0, math.radians(0.33))

        progress = sgn * x
        lat = y_m
        remain = d - progress
        if remain <= C['STRAIGHT_TOL']:
            break
        if progress > d + 0.35:
            break

        if remain > 0.25:
            v = C['STRAIGHT_SPEED']
        elif remain > 0.08:
            v = C['STRAIGHT_SLOW']
        else:
            v = C['STRAIGHT_CREEP']

        tail_k = 1.0
        if remain < C['STRAIGHT_HEAD_TAPER']:
            tail_k = max(0.0, remain) / C['STRAIGHT_HEAD_TAPER']

        # ---------------- 横偏低通 + 起步软放 ----------------
        if lat_f is None or C['STRAIGHT_LAT_FILTER'] >= 0.999:
            lat_f = lat
        else:
            lat_f += C['STRAIGHT_LAT_FILTER'] * (lat - lat_f)
        lat_ctrl = lat_f
        if soft > 0:
            lat_ctrl = lat_f * max(0.0, min(1.0, progress / soft))

        yaw_off = math.atan2(C['STRAIGHT_LAT_K'] * lat_ctrl,
                             C['STRAIGHT_V_REF'])
        yaw_off = max(-C['STRAIGHT_HEAD_MAX'],
                      min(C['STRAIGHT_HEAD_MAX'], yaw_off))
        cap = C['STRAIGHT_HEAD_MAX'] * (C['STRAIGHT_TAPER_FLOOR']
                                        + (1.0 - C['STRAIGHT_TAPER_FLOOR'])
                                        * tail_k)
        yaw_off = max(-cap, min(cap, yaw_off))
        yaw_des = ax - sgn * yaw_off

        head_err = math.atan2(math.sin(yaw_des - yaw_m),
                              math.cos(yaw_des - yaw_m))
        w_cmd = C['STRAIGHT_YAW_K'] * head_err
        w_lim = C['STRAIGHT_W_END'] + (C['STRAIGHT_W_MAX']
                                       - C['STRAIGHT_W_END']) * tail_k
        w_cmd = max(-w_lim, min(w_lim, w_cmd))
        if abs(w_cmd) < C['STRAIGHT_W_DEAD']:
            w_cmd = 0.0
        if steer_cap is not None and steer_cap > 0:
            cw = w_cap_for_steer(v, steer_cap) * 0.98
            w_cmd = max(-cw, min(cw, w_cmd))
        if spin_guard:
            lim = (abs(v) / MIN_TURN_R) * 0.85
            w_cmd = max(-lim, min(lim, w_cmd))
        w_f += C['STRAIGHT_W_FILTER'] * (w_cmd - w_f)

        # ---------------- 底盘 ----------------
        phi, r, spin = driver_steer(sgn * v, w_f)
        if spin:
            spin_t += DT
            v_act = 0.0
            w_tgt = w_f
        else:
            v_act = sgn * v
            w_tgt = w_f
        max_phi = max(max_phi, abs(phi))

        w_act += DT / STEER_TAU * (w_tgt - w_act)
        yaw += w_act * DT
        x += v_act * math.cos(yaw) * DT
        y += v_act * math.sin(yaw) * DT
        t += DT

        max_head = max(max_head, abs(math.degrees(yaw - ax)))
        max_lat = max(max_lat, abs(y))
        if progress <= 0.35:
            max_phi_early = max(max_phi_early, abs(phi))
        path.append((x, y, yaw))

    return dict(t=t, d=d, spin_t=spin_t,
                max_phi=max_phi, max_phi_early=max_phi_early,
                max_lat=max_lat, end_lat=y, max_head=max_head, path=path)


def show(tag, r):
    print("  %-22s 舵角%5.1f(起步%5.1f)  车头%5.1f  横偏峰%4.1f  终点%+5.2f  自转%.1fs"
          % (tag, math.degrees(r['max_phi']),
             math.degrees(r['max_phi_early']), r['max_head'],
             r['max_lat'] * 100, r['end_lat'] * 100, r['spin_t']))


def main():
    d = 1.50
    if '--dist' in sys.argv:
        d = float(sys.argv[sys.argv.index('--dist') + 1])

    print("底盘: wheelbase=%.3f track=%.3f 中央角上限 %.1f° min_turn_radius=%.4f"
          % (WHEELBASE, TRACK, math.degrees(STEER_MAX), MIN_TURN_R))
    print("自转判据: v=%.2f 时 |w|>%.3f;  v=%.2f(爬行) 时 |w|>%.3f"
          % (C['STRAIGHT_SPEED'], C['STRAIGHT_SPEED'] / MIN_TURN_R,
             C['STRAIGHT_CREEP'], C['STRAIGHT_CREEP'] / MIN_TURN_R))
    for deg in (10, 12, 15, 20):
        print("  中央%2d° -> 可见内轮%4.1f°   v=0.16 时 w上限 %.3f   v=0.03 时 %.3f"
              % (deg, math.degrees(central_to_inner(math.radians(deg))),
                 w_cap_for_steer(0.16, math.radians(deg)),
                 w_cap_for_steer(0.03, math.radians(deg))))
    print()

    print("(1) %.2fm 倒车, 起步离线 2.2cm / 车头偏 0.9°" % d)
    show('现在', simulate(dist=-d))
    show('+软放0.40', simulate(dist=-d, soft=0.40))
    show('+舵角15°', simulate(dist=-d, steer_cap=math.radians(15)))
    show('+舵角12°', simulate(dist=-d, steer_cap=math.radians(12)))
    show('+软放+舵角12°', simulate(dist=-d, soft=0.40,
                                   steer_cap=math.radians(12)))
    print()

    print("(2) 起步前 0.35m 的拐角(可见内轮角)")
    for tag, kw in (('现在', {}),
                    ('软放0.40', {'soft': 0.40}),
                    ('舵角12°', {'steer_cap': math.radians(12)}),
                    ('软放+舵角12°', {'soft': 0.40,
                                      'steer_cap': math.radians(12)})):
        r = simulate(dist=-d, **kw)
        print("  %-14s 起步最大 %5.1f°   全程最大 %5.1f°"
              % (tag, math.degrees(r['max_phi_early']),
                 math.degrees(r['max_phi'])))
    print()

    print("(3) 收尾爬行时底盘会不会切自转(v=0.03, W_END=0.10)")
    for tag, kw in (('现在', {}),
                    ('防自转', {'spin_guard': True}),
                    ('舵角12°', {'steer_cap': math.radians(12)})):
        r = simulate(dist=-d, **kw)
        print("  %-10s 自转 %.2fs %s"
              % (tag, r['spin_t'],
                 '<- 原地打转' if r['spin_t'] > 0.01 else '正常'))
    print()

    print("(4) 软放/舵角上限会不会让横偏收不回来(终点横偏, cm)")
    hdr = '  %-6s' % '距离'
    for s in (0.0, 0.30, 0.40, 0.60):
        hdr += '  软放%.2f' % s
    print(hdr + '   舵角12  软放+12')
    for d2 in (0.50, 1.00, 1.50, 3.30):
        row = '  %.2fm' % d2
        for s in (0.0, 0.30, 0.40, 0.60):
            row += '  %+6.2f' % (simulate(dist=-d2, soft=s)['end_lat'] * 100)
        row += '  %+6.2f' % (simulate(dist=-d2,
                                      steer_cap=math.radians(12))['end_lat'] * 100)
        row += '  %+6.2f' % (simulate(dist=-d2, soft=0.40,
                                      steer_cap=math.radians(12))['end_lat'] * 100)
        print(row)
    print()

    print("(5) 两个方向的起步(车头 +0.9 / -0.9), 看会不会偏一头")
    for dev in (0.9, -0.9):
        for tag, kw in (('现在', {}),
                        ('软放+12°', {'soft': 0.40,
                                      'steer_cap': math.radians(12)})):
            r = simulate(dist=-d, yaw_dev=math.radians(dev), **kw)
            print("  车头%+.1f°  %-10s 起步舵角 %5.1f°  终点 %+5.2fcm"
                  % (dev, tag, math.degrees(r['max_phi_early']),
                     r['end_lat'] * 100))
    print()

    print("(6) 正走(1.5m, 同样偏 2.2cm)有没有同一个毛病")
    show('现在', simulate(dist=d))
    show('软放+12°', simulate(dist=d, soft=0.40,
                               steer_cap=math.radians(12)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
