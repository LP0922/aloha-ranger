#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_track.py —— 直线跟踪 / 横移补偿的纯数学仿真（不连 ROS、不动车）

三个问题，逐个用模型验：
  1) "沿线走有点小歪"  —— 车头与目标方向差一点时，走的是 L 形不是直线
  2) "快到终点还在反复扭" —— 收尾 taper 松手 + 每次补位换轴向
  3) "横移角度偏差带来 y 偏移" —— 车头歪了但指令没补偿

模型不是精确的物理仿真，只保留最能解释现象的那几项：
  · 直行：世界前进方向 = 车头 + 舵角固定误差（车一直往一边偏）
  · 横移：世界前进方向 = 车头 + 车体系指令方向 + 舵角误差
跑法：python3 t_track.py
"""

import math

DT = 0.05


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def deg(x):
    return math.degrees(x)


# ---------------------------------------------------------------- 1) 轴向
def l_shape_vs_line(dist=1.83, head_err_deg=5.0):
    """车头与"指向目标"差 head_err 时：L 形走法 vs 直接沿目标方向走。

    返回 (L 形最大偏离直线的距离, 直线走法的偏离)。
    """
    a = math.radians(head_err_deg)
    u = dist * math.cos(a)          # 沿车头直行
    v = dist * math.sin(a)          # 再横移
    # L 形的拐点离 A→B 直线的距离：横移段中点处最远
    mx, my = u, 0.0
    tx, ty = dist * math.cos(a), dist * math.sin(a)
    # 直线 AB 的单位法向
    nx, ny = -math.sin(a), math.cos(a)
    d_mid = abs((mx * nx + my * ny))
    return d_mid, 0.0, (u, v)


# ---------------------------------------------------------------- 2) 直行
def sim_straight(dist=1.83, v=0.16, w_max=0.20, lat_k=0.60, yaw_k=3.00,
                 taper=0.30, floor=0.0, filt=0.35, v_ref=0.12,
                 w_end=0.10, w_dead=0.030,
                 steer_err_deg=2.5):
    """沿 x 轴直行，舵角有固定误差（车持续偏向一侧）。

    参数与 mission.Straight 保持一致（末端振荡的专项对比见 t_end_osc.py）。
    返回 (终点横向偏差, 过程峰值横向偏差, 终点车头角(度), 用时)
    """
    x = y = 0.0
    yaw = 0.0
    w_f = 0.0
    t = 0.0
    prog = 0.0
    max_lat = 0.0
    steer_err = math.radians(steer_err_deg)

    while prog < dist - 0.02 and t < 90.0:
        remain = dist - prog
        lat = y
        if remain > 0.25:
            vv = v
        elif remain > 0.08:
            vv = 0.06
        else:
            vv = 0.03

        tail_k = 1.0
        if remain < taper:
            tail_k = max(0.0, remain) / taper

        # 分母固定参考速度：减速不放大纠偏角（原来用 max(vv, 0.05)）
        yaw_off = math.atan2(lat_k * lat, v_ref)
        yaw_off = max(-math.radians(6), min(math.radians(6), yaw_off))
        cap = math.radians(6) * (floor + (1.0 - floor) * tail_k)
        yaw_off = max(-cap, min(cap, yaw_off))
        yaw_des = -yaw_off

        head = wrap(yaw_des - yaw)
        w_lim = w_end + (w_max - w_end) * tail_k
        w_cmd = max(-w_lim, min(w_lim, yaw_k * head))
        if abs(w_cmd) < w_dead:
            w_cmd = 0.0
        w_f += filt * (w_cmd - w_f)

        yaw += w_f * DT
        world = yaw + steer_err            # 实际前进方向
        x += vv * math.cos(world) * DT
        y += vv * math.sin(world) * DT
        prog = x
        max_lat = max(max_lat, abs(y))
        t += DT

    return y, max_lat, deg(yaw), t


# ---------------------------------------------------------------- 3) 横移
def sim_shift(d=1.80, theta_base=math.pi / 2, v=0.16,
              steer_err_deg=2.0, yaw_end_deg=3.0,
              alpha_comp=True, perp_k=0.0, perp_max_deg=12.0):
    """侧移 d 米。过程中车头逐渐歪到 yaw_end_deg（打滑/四轮不同步）。

    alpha_comp: 指令方向是否减掉当前车头偏差
    perp_k:     垂直偏差反馈增益（0 = 关）

    返回 (终点垂直于目标方向的偏差, 终点沿目标方向走了多少, 用时)
    """
    x = y = 0.0
    t = 0.0
    done = 0.0
    steer_err = math.radians(steer_err_deg)
    yaw_end = math.radians(yaw_end_deg)

    while done < d - 0.03 and t < 60.0:
        remain = max(d - done, 0.0)
        yaw = yaw_end * min(1.0, max(done, 0.0) / d)      # 车头慢慢歪
        dyaw = yaw

        perp = -math.sin(theta_base) * x + math.cos(theta_base) * y
        corr = 0.0
        if perp_k > 0 and remain > 0.15:
            corr = math.atan2(perp_k * perp, max(remain, 0.40))
            lim = math.radians(perp_max_deg)
            corr = max(-lim, min(lim, corr))

        theta_cmd = theta_base - (dyaw if alpha_comp else 0.0) - corr
        lim = math.radians(89.5)      # max_steer_angle_parallel，vx 必须为正
        theta_cmd = max(-lim, min(lim, theta_cmd))

        if remain > 0.25:
            vv = v
        elif remain > 0.10:
            vv = 0.06
        else:
            vv = 0.04

        world = theta_cmd + dyaw + steer_err
        x += vv * math.cos(world) * DT
        y += vv * math.sin(world) * DT
        done += vv * math.cos(world - theta_base) * DT
        t += DT

    perp_end = -math.sin(theta_base) * x + math.cos(theta_base) * y
    along = math.cos(theta_base) * x + math.sin(theta_base) * y
    return perp_end, along, t


# ---------------------------------------------------------------- 输出
def main():
    print('=' * 62)
    print(' 1) 轴向：车头与"指向目标"差 5° 时走成什么样')
    print('=' * 62)
    off, _, (u, v) = l_shape_vs_line()
    print('   旧（轴向=车头，走 L 形）：直行 %.2fm + 横移 %.2fm' % (u, v))
    print('        路径离 A→B 直线最远 %.1fcm  ← 这就是"沿着线走有点小歪"' % (off * 100))
    print('   新（轴向=指向目标，夹角<8° 直接走）：偏离 0.0cm')

    print()
    print('=' * 62)
    print(' 2) 直行：舵角固定误差 2.5°，1.83m')
    print('=' * 62)
    print('   %-28s %8s %8s %8s' % ('参数', '终点横偏', '峰值横偏', '用时'))
    for label, kw in (
        ('旧 W_MAX=0.12 KYAW=2.60 taper=.25/0',
         dict(w_max=0.12, yaw_k=2.60, taper=0.25, floor=0.0)),
        ('现在 taper=.30/0 + 末端限速',
         dict(w_max=0.20, yaw_k=3.00, taper=0.30, floor=0.0)),
    ):
        lat, mx, yaw, t = sim_straight(**kw)
        print('   %-28s %7.2fcm %7.2fcm %7.1fs'
              % (label, lat * 100, mx * 100, t))

    print()
    print('   舵角误差再大一点：')
    print('   %-28s %8s %8s' % ('参数', '终点横偏', '峰值横偏'))
    for err in (2.5, 4.0, 6.0):
        a, ma, _, _ = sim_straight(w_max=0.12, yaw_k=2.60,
                                   taper=0.25, floor=0.0,
                                   steer_err_deg=err)
        b, mb, _, _ = sim_straight(steer_err_deg=err)
        print('   误差 %.1f°   旧 %5.2f/%5.2fcm    新 %5.2f/%5.2fcm'
              % (err, a * 100, ma * 100, b * 100, mb * 100))

    print()
    print('=' * 62)
    print(' 3) 横移 1.80m：车头歪 3° + 舵角误差 2°')
    print('=' * 62)
    print('   %-34s %9s %9s' % ('做法', '垂直偏差', '沿向实走'))
    cases = (
        ('旧：方向写死，不补偿', dict(alpha_comp=False, perp_k=0.0)),
        ('+ 车头偏差补偿(alpha)', dict(alpha_comp=True, perp_k=0.0)),
        ('+ 垂直偏差闭环(perp)', dict(alpha_comp=True, perp_k=0.85)),
    )
    for label, kw in cases:
        perp, along, t = sim_shift(**kw)
        print('   %-34s %8.2fcm %8.2fm' % (label, perp * 100, along))

    print()
    print('   只看 alpha 补偿，车头歪的程度不同：')
    print('   %-12s %10s %10s' % ('车头歪', '不补偿', '补偿后'))
    for yawd in (1.0, 3.0, 5.0):
        a, _, _ = sim_shift(yaw_end_deg=yawd, alpha_comp=False)
        b, _, _ = sim_shift(yaw_end_deg=yawd, alpha_comp=True, perp_k=0.85)
        print('   %-12s %9.2fcm %9.2fcm' % ('%.0f°' % yawd, a * 100, b * 100))

    print()
    print('   纯侧移（theta=90°）时垂偏闭环能修的一侧：')
    a, _, _ = sim_shift(steer_err_deg=2.0, yaw_end_deg=0.0, perp_k=0.0)
    b, _, _ = sim_shift(steer_err_deg=2.0, yaw_end_deg=0.0, perp_k=0.85)
    print('   舵角误差 2°，车头不歪：不加闭环 %.2fcm，加闭环 %.2fcm'
          % (a * 100, b * 100))
    a, _, _ = sim_shift(steer_err_deg=-2.0, yaw_end_deg=0.0, perp_k=0.0)
    b, _, _ = sim_shift(steer_err_deg=-2.0, yaw_end_deg=0.0, perp_k=0.85)
    print('   舵角误差 -2°（反方向）：不加闭环 %.2fcm，加闭环 %.2fcm'
          % (a * 100, b * 100))
    print('   （反方向那侧被 ±89.5° 的舵角上限卡住，闭环基本修不动 ——')
    print('     这是 PARALLEL 模式 steer=atan(vy/vx) 的物理极限，')
    print('     剩下的靠 static_nav 收尾那一次短横移吃掉）')


if __name__ == '__main__':
    main()
