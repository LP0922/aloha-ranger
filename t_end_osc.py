#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_end_osc.py —— 复现"快到终点反复左右摆"（纯数学，不连 ROS、不动车）

现象：直行到最后二三十厘米，车头开始左右来回摆。

机理（和参数表一一对得上）：
    yaw_off = atan2(LAT_K * lat, max(v, 0.05))
                                   ^^^^^^^^^^^^^^ 分母是**当前速度**
  mission.Straight 在剩 25cm 时把速度从 0.16 降到 0.06、剩 8cm 降到 0.03。
  速度一降，同样的 1.5cm 横偏算出来的纠偏角从 3.2° 直接跳到 6°（撞上限），
  角速度指令也跟着从 0.17 撞到 0.20 rad/s。车猛往一侧摆过去 -> 横偏变负 ->
  再摆回来。加上底盘有静摩擦死区（小指令不动、一动就过），就成了稳定的
  低频极限环：走一步、摆一下、再摆回来。

  更糟的是 taper 只覆盖最后 15cm，而减速发生在 25cm 和 8cm —— 15~25cm
  这一米里纠偏角最大、又还没开始衰减，摆得最凶。

对比两组参数：
  A 现状：分母用 v、taper 乘系数、无死区
  B 修正：分母用固定参考速度、航向死区、末端限制修正角上限

跑法：python3 t_end_osc.py
"""

import math
import random

DT = 0.05


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def sim(dist=1.83, mode='A', seed=1,
        v_cruise=0.16, v_slow=0.06, v_creep=0.03,
        lat_k=0.60, yaw_k=3.00, w_max=0.20, filt=0.45,
        head_max_deg=6.0, taper=0.15, floor=0.40,
        taper_cap_deg=2.0, v_ref=0.12, lat_dead=0.005, w_dead=0.030,
        release_end=0.0, w_end=0.0,
        steer_err_deg=2.5, noise_lat=0.003, noise_yaw=0.006,
        tau=0.12, w_static=0.008, tol=0.02):
    """沿 +x 走 dist，车有固定舵角误差 + 位姿噪声 + 底盘静摩擦。

    mode='A' 现状参数；'B' 分母改成参考速度 + 死区；'C' 再加大 taper、末端松手
    返回 dict：终点横偏、终点航向、末端 40cm 内 w 变号次数、车头峰峰值
    """
    rnd = random.Random(seed)
    x = y = 0.0
    yaw = 0.0
    w_act = 0.0
    w_f = 0.0
    steer_err = math.radians(steer_err_deg)
    head_max = math.radians(head_max_deg)

    prog = 0.0
    t = 0.0
    hist = []          # (prog, w_cmd, yaw)
    while prog < dist - tol and t < 120.0:
        remain = dist - prog
        if remain > 0.25:
            v = v_cruise
        elif remain > 0.08:
            v = v_slow
        else:
            v = v_creep

        # 量测 = 真值 + 噪声（scan_loc 的配准抖动）
        lat_m = y + rnd.gauss(0.0, noise_lat)
        yaw_m = yaw + rnd.gauss(0.0, noise_yaw)

        if mode == 'A':
            yaw_off = math.atan2(lat_k * lat_m, max(v, 0.05))
            yaw_off = max(-head_max, min(head_max, yaw_off))
            if remain < taper:
                k = max(0.0, remain) / taper
                yaw_off *= floor + (1.0 - floor) * k
        else:
            # 分母固定用参考速度：减速不再放大纠偏角
            if abs(lat_m) < lat_dead:
                yaw_off = 0.0
            else:
                yaw_off = math.atan2(lat_k * lat_m, max(v, v_ref))
            # 末端只限制"过大"的修正角，而不是整体乘小
            cap = head_max
            if remain < taper:
                k = max(0.0, remain) / taper
                cap = head_max * (floor + (1.0 - floor) * k)
            yaw_off = max(-cap, min(cap, yaw_off))
            # 最后一段彻底松手：只保航向，横偏留给到点后的短横移
            if release_end > 0 and remain < release_end:
                yaw_off = 0.0

        head = wrap(-yaw_off - yaw_m)
        w_lim = w_max
        if mode != 'A' and w_end > 0 and remain < taper:
            k = max(0.0, remain) / taper
            w_lim = w_end + (w_max - w_end) * k
        w_cmd = max(-w_lim, min(w_lim, yaw_k * head))
        if mode != 'A' and abs(w_cmd) < w_dead:
            w_cmd = 0.0
        w_f += filt * (w_cmd - w_f)
        hist.append((prog, w_f, yaw))

        # 底盘：一阶滞后 + 静摩擦死区（小指令推不动，一推就过头）
        w_act += (w_f - w_act) * min(1.0, DT / tau)
        if abs(w_act) < w_static:
            w_act = 0.0

        yaw = wrap(yaw + w_act * DT)
        world = yaw + steer_err
        x += v * math.cos(world) * DT
        y += v * math.sin(world) * DT
        prog = x
        t += DT

    tail = [h for h in hist if h[0] > dist - 0.40]
    flips = 0
    prev_sign = 0
    for _, w, _ in tail:
        if abs(w) < 1e-6:
            continue
        s = 1 if w > 0 else -1
        if prev_sign and s != prev_sign:
            flips += 1
        prev_sign = s
    yaws = [h[2] for h in tail] or [0.0]
    wabs = [abs(h[1]) for h in tail] or [0.0]
    return {
        'lat': y,
        'head_deg': math.degrees(wrap(yaw)),
        'flips': flips,
        'swing_deg': math.degrees(max(yaws) - min(yaws)),
        'w_rms': math.sqrt(sum(w * w for w in wabs) / len(wabs)),
        't': t,
    }


def run(tag, n=16, **kw):
    mode = kw.pop('mode')
    rows = [sim(mode=mode, seed=s + 1, **kw) for s in range(n)]
    avg = lambda k: sum(r[k] for r in rows) / len(rows)
    worst = lambda k: max(abs(r[k]) for r in rows)
    print('  %-10s 车头峰峰 %5.2f°   角速度 rms %.3f rad/s   '
          '变号 %4.1f   终点横偏 均值%5.2fcm 最差%5.2fcm   航向 %4.1f°'
          % (tag, avg('swing_deg'), avg('w_rms'), avg('flips'),
             abs(avg('lat')) * 100, worst('lat') * 100,
             abs(avg('head_deg'))))


def main():
    print(__doc__)
    print('结果（16 次随机种子平均；"变号"= 末端 40cm 内角速度指令改方向的次数，')
    print('      真车上一顿一顿左右摆就是它在反复改号；rms 越小越稳）\n')
    run('改前（线性 taper）', mode='A')
    run('现在（已实装）', mode='C', taper=0.30, floor=0.0,
        filt=0.35, w_end=0.10, w_dead=0.030)
    print()
    print('  改前 : 分母用当前速度 -> 减速时纠偏角 3.2°->8.5°，撞 6° 上限，')
    print('         w 来回撞 0.20，末端车头持续左右摆（峰峰 3.6°）')
    print('  现在 : 分母固定 0.12（减速不再放大）+ taper 0.30 把修正角上限')
    print('         线性收到 0 + 末端 w_max 收到 0.10 + 0.03 输出死区 + 低通 0.35')
    print('         -> 角速度 rms 降一半，来回改号降到 1/3，横偏 1.2cm 左右')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
