#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_line.py —— 离线验证「起步偏 A」和「沿 AB 走成平行线」这两个问题。

纯数学，不连 ROS，不动车。控制律和 mission.Straight.along 保持一致：
    yaw_off = clamp(atan2(LAT_K * lat, V_REF), ±HEAD_MAX)   # 分母是参考速度
    收尾 taper 只收"修正角上限"，不是整体乘小
    w = clamp(YAW_K * (yaw_des - yaw), ±W_END..W_MAX)
    输出死区 + 一阶低通
底盘按"一阶滞后 + 静摩擦+舵角偏差"近似（四轮四转的脾气）。

两个场景：
  1) 车在 A 点旁边 15cm、车头偏 8° 起步，走 1.8m 到 B。
     · 旧：lat 相对"进入位置" → 全程沿偏移的平行线，终点仍偏 15cm
     · 新：lat 相对 A→B 那条线 → 一路往线上收
  2) 起步先回 A（横移 + 短直行），看搬完之后离 A 还剩多少。
"""
import math
import random

DT = 0.05

# ---- 与 mission.py 一致的参数 ----
V_CRUISE, V_SLOW, V_CREEP = 0.16, 0.06, 0.03
LAT_K = 0.60
YAW_K = 3.00
V_REF = 0.12
HEAD_MAX_DEG = 6.0
W_MAX = 0.20
W_END = 0.10
TAPER = 0.30
TAPER_FLOOR = 0.0
W_DEAD = 0.030
W_FILTER = 0.35
TOL = 0.02

TAU = 0.12          # 底盘角速度一阶滞后
W_STATIC = 0.008    # 静摩擦：小于这个角速度推不动


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def run_leg(dist=1.8, lat_start=0.15, yaw_start_deg=8.0, use_line=True,
            steer_err_deg=2.5, noise_lat=0.003, noise_yaw=0.006,
            seed=1, trace=False):
    """从 (0, lat_start) 沿 +x 走 dist 到 B 附近。

    use_line=True  → 横偏相对 y=0 那条线（A→B 的正确线）
    use_line=False → 横偏相对"进入时的高度"（旧行为）
    返回 dict：终点横偏、过程最大横偏、终点航向、用时、轨迹
    """
    rnd = random.Random(seed)
    x, y = 0.0, lat_start
    yaw = math.radians(yaw_start_deg)
    w_act = 0.0
    w_f = 0.0
    t = 0.0
    max_lat = abs(lat_start)
    traj = []

    while x < dist - TOL and t < 120.0:
        remain = dist - x
        v = V_CRUISE if remain > 0.25 else (V_SLOW if remain > 0.08 else V_CREEP)

        y_m = y + rnd.gauss(0.0, noise_lat)
        yaw_m = yaw + rnd.gauss(0.0, noise_yaw)

        lat = y_m if use_line else (y_m - lat_start)

        tail_k = 1.0
        if remain < TAPER:
            tail_k = max(0.0, remain) / TAPER

        yaw_off = math.atan2(LAT_K * lat, V_REF)
        head_max = math.radians(HEAD_MAX_DEG)
        yaw_off = max(-head_max, min(head_max, yaw_off))
        cap = head_max * (TAPER_FLOOR + (1.0 - TAPER_FLOOR) * tail_k)
        yaw_off = max(-cap, min(cap, yaw_off))

        head_err = wrap(-yaw_off - yaw_m)
        w_cmd = YAW_K * head_err
        w_lim = W_END + (W_MAX - W_END) * tail_k
        w_cmd = max(-w_lim, min(w_lim, w_cmd))
        if abs(w_cmd) < W_DEAD:
            w_cmd = 0.0
        w_f += W_FILTER * (w_cmd - w_f)

        w_act += (w_f - w_act) * min(1.0, DT / TAU)
        if abs(w_act) < W_STATIC:
            w_act = 0.0

        yaw = wrap(yaw + w_act * DT)
        world = yaw + math.radians(steer_err_deg)
        x += v * math.cos(world) * DT
        y += v * math.sin(world) * DT

        max_lat = max(max_lat, abs(y))
        if trace and int(t / DT) % 4 == 0:
            traj.append((x, y))
        t += DT

    return {'lat': y, 'max_lat': max_lat, 'head': math.degrees(wrap(yaw)),
            't': t, 'x': x, 'traj': traj}


def return_to_a(lat_before=0.15, du_before=0.0, lat_err=0.004,
                along_err=0.006, seed=1):
    """起步回 A 的数学等价：摆正 → 横移补侧向 → 直行补沿轴。

    横移是 odom 闭环（残差 ~4mm），直行是 map 闭环（残差 ~6mm）；
    小于 2cm 的补偿按 START_FIX_MIN_STEP 不动。返回搬完后离 A 的残差。
    """
    rnd = random.Random(seed)
    lat = rnd.gauss(0.0, lat_err)
    du = du_before + rnd.gauss(0.0, along_err)
    if abs(du) < 0.02:
        du = 0.0
    return math.hypot(lat, du)


def main():
    print(__doc__)
    print('=' * 74)

    print('\n【场景 1】车在 A 旁边 15cm、车头偏 8°，走 1.8m 到 B（12 次随机平均）')
    for tag, use_line in (('旧：按进入位置量', False), ('新：按 A→B 线量', True)):
        rows = [run_leg(use_line=use_line, seed=s + 1) for s in range(12)]
        avg = lambda k: sum(r[k] for r in rows) / len(rows)
        print('  %-18s 终点横偏 %6.1fcm   过程峰值 %5.1fcm   '
              '终点航向 %+5.1f°'
              % (tag, avg('lat') * 100, avg('max_lat') * 100, avg('head')))

    print('\n  舵角偏差的影响（同一个 15cm 起步，按 A→B 线量）：')
    for se in (0.0, 1.0, 2.5):
        rows = [run_leg(use_line=True, steer_err_deg=se, seed=s + 1)
                for s in range(12)]
        avg = lambda k: sum(r[k] for r in rows) / len(rows)
        print('    舵角差 %.1f° -> 终点横偏 %5.1fcm' % (se, avg('lat') * 100))

    print('\n【场景 2】起步先回 A：15cm 侧向 + 8° 车头（12 次平均）')
    offs = [return_to_a(seed=s + 1) for s in range(12)]
    avg_off = sum(offs) / len(offs)
    print('  回完离 A 残差 均值 %.0fmm  最差 %.0fmm' %
          (avg_off * 1000, max(offs) * 1000))

    print('\n【场景 3】回 A 之后剩下的残差，再走 1.8m 到 B（舵角差 2.5° 的最坏情况）')
    rows = []
    for s in range(12):
        off = return_to_a(seed=s + 1)
        rows.append(run_leg(lat_start=off, yaw_start_deg=0.8, use_line=True,
                            seed=s + 1))
    avg = lambda k: sum(r[k] for r in rows) / len(rows)
    print('  终点横偏 %6.1fcm   过程峰值 %5.1fcm   终点航向 %+5.1f°'
          % (avg('lat') * 100, avg('max_lat') * 100, avg('head')))

    print('\n【场景 4】不同起步偏差下，光靠"沿路收"能不能吃到 1cm 以内')
    print('  （6° 纠偏角，横移速度约 1.7cm/s：15cm 要走 9s ≈ 1.4m）')
    for start in (0.02, 0.05, 0.08, 0.15, 0.25):
        rows = [run_leg(lat_start=start, yaw_start_deg=0.0, use_line=True,
                        steer_err_deg=0.0, noise_lat=0.0, noise_yaw=0.0,
                        seed=1)]
        r = rows[0]
        print('    起步 %5.1fcm -> 终点 %5.1fcm（走完 1.8m）'
              % (start * 100, r['lat'] * 100))

    print('\n【结论】')
    print('  旧写法：起步偏多少，终点还是偏多少 —— 这就是"一路有固定偏差"。')
    print('  新写法：偏差会往线上收；但 6° 的纠偏能力有限，'
          '起步 15cm 以上光靠走是收不干净的，')
    print('          所以 do_rect_round 先用 _return_to 把自己搬回 A，'
          '再按固定线走。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
