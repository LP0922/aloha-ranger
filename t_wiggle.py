# -*- coding: utf-8 -*-
"""t_wiggle.py —— 直行/倒车"蛇形"的量化仿真。

现场：无导航的直行和倒车一走一扭。两者共用 Straight.along()，同一个控制环。

控制律（mission.py along()）：

    yaw_off  = atan2(LAT_K * lat, V_REF)          横偏 -> 期望转头角
    yaw_des  = ax - sgn * yaw_off
    head_err = yaw_des - yaw
    w_cmd    = YAW_K * head_err                    -> 撞 W_MAX 就饱和
    死区 W_DEAD + 一阶低通 W_FILTER

当前 LAT_K=0.60、V_REF=0.12、YAW_K=3.0：

    1cm 横偏 -> atan(0.6*0.01/0.12) = 2.86° 转头角
             -> w_cmd = 3*0.05 = 0.15 rad/s = 8.6°/s

而 scan_loc 的 map 位姿位置抖动实测约 1cm（静止时 x 在 -1.00~-1.02 之间跳）。
这份抖动原样走完上面这条链，就变成舵角的来回摆 —— 视觉上就是"一扭一扭"。

底盘模型沿用 t_line.py 那套（一阶滞后 + 静摩擦 + 2.5° 舵角常偏），
只把量测噪声改成实测值。指标里加「换向次数」：舵角左右翻几次就是扭几扭。
"""

import math
import random

DT = 0.05
V_CRUISE, V_SLOW, V_CREEP = 0.16, 0.06, 0.03
LAT_K, YAW_K, V_REF = 0.60, 3.00, 0.12
HEAD_MAX = math.radians(6.0)
W_MAX, W_END = 0.20, 0.10
TAPER, TAPER_FLOOR = 0.30, 0.0
W_DEAD, W_FILTER = 0.030, 0.35
TOL = 0.02
TAU, W_STATIC = 0.12, 0.008
STEER_ERR = math.radians(2.5)


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def run(dist=1.5, sgn=1.0, lat_noise=0.010, yaw_noise=math.radians(0.33),
        lat_k=LAT_K, yaw_k=YAW_K, w_max=W_MAX, w_end=W_END,
        w_filter=W_FILTER, w_dead=W_DEAD, lat_filter=0.0,
        steer_err=STEER_ERR, seed=11, y_start=0.0):
    rnd = random.Random(seed)
    x = 0.0
    y = y_start
    yaw = 0.0
    w_act = w_f = lat_f = 0.0
    t = 0.0
    max_lat = 0.0
    flips = 0
    prev = 0
    w_sq = 0.0
    yaw_sq = 0.0
    n = 0

    while t < 120.0:
        remain = dist - sgn * (x if sgn > 0 else x)
        # 用沿轴投影算进度（倒车时 x 在减小）
        progress = sgn * x
        remain = dist - progress
        if remain <= TOL:
            break
        if progress > dist + 0.35:
            break

        v = V_CRUISE if remain > 0.25 else (V_SLOW if remain > 0.08 else V_CREEP)

        # ---- 量测（延迟忽略，噪声按实测）----
        y_m = y + rnd.gauss(0.0, lat_noise)
        yaw_m = yaw + rnd.gauss(0.0, yaw_noise)
        # 注意：**不要**乘 sgn。mission 里 lat 是世界系横向偏差，和前进/后退
        # 无关；方向翻转只体现在 yaw_des = ax - sgn*yaw_off 这一处。
        lat = y_m
        if lat_filter > 0:
            lat_f += lat_filter * (lat - lat_f)
            lat = lat_f

        tail_k = 1.0 if remain >= TAPER else max(0.0, remain) / TAPER
        yaw_off = math.atan2(lat_k * lat, V_REF)
        yaw_off = max(-HEAD_MAX, min(HEAD_MAX, yaw_off))
        cap = HEAD_MAX * (TAPER_FLOOR + (1.0 - TAPER_FLOOR) * tail_k)
        yaw_off = max(-cap, min(cap, yaw_off))

        head_err = wrap(-sgn * yaw_off - yaw_m)
        w_cmd = yaw_k * head_err
        w_lim = w_end + (w_max - w_end) * tail_k
        w_cmd = max(-w_lim, min(w_lim, w_cmd))
        if abs(w_cmd) < w_dead:
            w_cmd = 0.0
        w_f += w_filter * (w_cmd - w_f)

        w_act += (w_f - w_act) * min(1.0, DT / TAU)
        if abs(w_act) < W_STATIC:
            w_act = 0.0

        yaw = wrap(yaw + w_act * DT)
        world = yaw + steer_err
        x += sgn * v * math.cos(world) * DT
        y += sgn * v * math.sin(world) * DT

        max_lat = max(max_lat, abs(y))
        s = 0 if abs(w_act) < 1e-4 else (1 if w_act > 0 else -1)
        if s and prev and s != prev:
            flips += 1
        if s:
            prev = s
        w_sq += w_act * w_act
        yaw_sq += yaw_m * yaw_m
        n += 1
        t += DT

    n = max(n, 1)
    return dict(lat=y, max_lat=max_lat, flips=flips, t=t,
                w_rms=math.sqrt(w_sq / n), dist=x * sgn)


def show(name, **kw):
    r = run(**kw)
    print("  %-36s 峰值 %5.2fcm  终点 %+5.2fcm  换向 %2d次  角速度rms %.4f"
          % (name, r['max_lat'] * 100, r['lat'] * 100, r['flips'], r['w_rms']))
    return r


def main():
    print("1.5m 直行，2.5° 舵角常偏，底盘一阶滞后 0.12s\n")

    print("① 噪声从 0 加到实测 1cm —— 看什么时候开始扭")
    for nz, tag in ((0.0, '0（理想）'), (0.003, '3mm（老脚本假设）'),
                    (0.005, '5mm'), (0.010, '10mm（实测）'),
                    (0.015, '15mm')):
        show('lat_noise=%s' % tag, lat_noise=nz)

    print("\n② 固定实测 1cm，只降 LAT_K")
    for k in (0.50, 0.40, 0.30, 0.20):
        show('LAT_K=%.2f' % k, lat_k=k)

    print("\n③ 固定实测 1cm，只加横偏量测低通（LAT_K 仍 0.60）")
    for f in (0.30, 0.20, 0.12, 0.10, 0.08):
        show('lat_filter=%.2f' % f, lat_filter=f)

    print("\n④ 组合 LAT_K + 量测低通")
    for k, f in ((0.45, 0.25), (0.40, 0.20), (0.35, 0.15)):
        show('LAT_K=%.2f + filter=%.2f' % (k, f), lat_k=k, lat_filter=f)

    print("\n⑤ 只收角速度上限（治标）")
    for wm in (0.14, 0.10, 0.08):
        show('W_MAX=%.2f' % wm, w_max=wm, w_end=min(wm, 0.08))

    print("\n⑥ 综合候选")
    CAND = dict(lat_k=0.40, lat_filter=0.20, w_max=0.14, w_end=0.08)
    show('LAT_K=0.40 filter=0.20 W_MAX=0.14', **CAND)

    print("\n⑦ 倒车（sgn=-1）")
    show('当前', sgn=-1.0)
    show('候选', sgn=-1.0, **CAND)

    print("\n⑧ 正常工况回归：噪声小（3mm）时候选不能比当前差")
    show('当前  3mm', lat_noise=0.003)
    show('候选  3mm', lat_noise=0.003, **CAND)

    print("\n解读：")
    print("  · 换向次数 = 舵角左右翻几次，现场就是'扭几扭'。")
    print("  · 噪声 3mm 时不扭，1cm 开始扭 —— 说明不是控制律本身发散，")
    print("    而是把量测抖动放大了：1cm x 0.6 / 0.12 = 2.86° 转头角，")
    print("    乘 YAW_K=3 就是 8.6°/s，远超 W_DEAD=0.03 的死区。")
    print("  · 候选做法：降增益 + 量测低通 + 收角速度上限，三管齐下。")
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
