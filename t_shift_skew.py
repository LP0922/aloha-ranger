#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_shift_skew.py —— 横移"主动斜走"的离线验证（车不动、不连 ROS）。

背景：正侧移发 90° 时，vx 被 mission 兜成 SHIFT_VX_MIN=0.2mm/s，舵角恒
被驱动裁在 max_steer_angle_parallel=89.95°。于是"车头歪了 dyaw、指令减去
dyaw 补偿"这条路彻底走不通 —— 补偿角 90-dyaw 一旦越过 89.95 就被裁掉，
世界系方向变成 yaw0+dyaw+89.95，误差直接等于 dyaw。

主动走 90-SKEW 后，指令角 85-dyaw，只要 |dyaw| < SKEW 就完全不被裁，
世界系方向严格等于 yaw0+85。轨迹从"随车头漂移而弯"变成一条真直线。

本脚本验证四件事：
  ① 补偿余量：|dyaw| < SKEW 时世界方向误差 ~0；SKEW=0（老方案）时误差
     就等于 dyaw 本身。
  ② 轨迹直线度：车头按 2.6°/m 漂 + 随机抖动，比两条轨迹相对各自名义直
     线的最大偏离。
  ③ 段末补位够不够：每段 0.70m 的 perp 预算 = 0.70*tan(SKEW)，看是否落在
     _mid_perp 的 12cm 单步上限内。
  ④ 耗时：斜走让沿目标方向的进度按 cos(SKEW) 缩，多花多少时间。

用法：python3 t_shift_skew.py
"""
import math
import random

# ---- 与 mission.py 对齐 ----
SHIFT_SPEED = 0.16
SHIFT_VX_MIN = 0.0002
SHIFT_TOL = 0.03
SHIFT_SEG = 0.70
SHIFT_SEG_MIN = 0.25
SHIFT_MID_YAW = 2.0
SHIFT_MID_PERP = 0.030
SHIFT_MID_STEP = 0.12
SHIFT_YAW_MAX = 8.0
SHIFT_SKEW = 3.0
STEER_LIM = 89.95          # max_steer_angle_parallel = 1.570rad
K_YAW = 2.60               # 实测车头漂移速率（度/米），15:05 那次
FIX_YAW_RES = 0.15         # Rotator 摆正残余（度）
FIX_PERP_RES = 0.006       # _mid_perp 一轮补完残余（m）


def cmd_of(theta_go, dyaw, v=SHIFT_SPEED):
    """复刻 mission.Shifter.run 里"目标方向 -> /cmd_vel -> 实际方向"。

    返回 (实际世界系方向 rad, 速度 m/s)。世界系方向 = 车头角 + 舵角。
    """
    tc = theta_go - dyaw
    vx = v * math.cos(tc)
    vy = v * math.sin(tc)
    vx = max(vx, SHIFT_VX_MIN)              # mission 里的保底
    steer = math.atan2(vy, vx)
    lim = math.radians(STEER_LIM)
    steer = max(-lim, min(lim, steer))       # 驱动钳位
    return dyaw + steer, math.hypot(vx, vy)


# ---------------------------------------------------------------- ① 补偿余量
def test_margin():
    print("① dyaw 补偿余量（世界系方向误差）")
    print("   %6s | %12s | %12s | %12s"
          % ('dyaw', 'SKEW=0(老)', 'SKEW=3(新)', 'SKEW=5'))
    bad = 0
    for dyaw_deg in (0, -1, -2, -3, -5, -8):
        row = []
        for skew in (0.0, 3.0, 5.0):
            th = math.radians(90.0 - skew)
            world, _ = cmd_of(th, math.radians(dyaw_deg))
            err = math.degrees(world - th)
            row.append(err)
        print("   %5.0f° | %11.2f° | %11.2f° | %11.2f°"
              % (dyaw_deg, row[0], row[1], row[2]))
    # 带宽内（|dyaw| <= SHIFT_SKEW）误差应 <0.1°
    for dyaw_deg in (0, -1, -2, -3):
        th = math.radians(90.0 - SHIFT_SKEW)
        world, _ = cmd_of(th, math.radians(dyaw_deg))
        if abs(math.degrees(world - th)) > 0.1:
            bad += 1
    print("   => SKEW=%.0f、|dyaw|<=%.0f° 全部 <0.1°：%s\n"
          % (SHIFT_SKEW, SHIFT_SKEW, '是' if bad == 0 else '否，%d 组超差' % bad))
    return bad == 0


# ---------------------------------------------------------------- ② 轨迹
def simulate(d=1.80, skew_deg=5.0, segments=True, jitter=0.0, seed=7,
             k_yaw=-K_YAW):
    """跑一次横移，返回轨迹点、指标。

    k_yaw 带符号（度/米），默认负 = 车头往负方向歪。这个符号是整件事的关键：
    theta=+90° 时只有 dyaw 变负，补偿角 90-dyaw 才会越过 89.95° 被裁；变正
    时补偿角变小、不撞限幅，老方案照样能走直。所以老方案"时好时坏"不是随机
    故障，是**漂移方向决定的**。斜走后再看，两个方向都在余量内。
    """
    rng = random.Random(seed)
    theta_go = math.radians(90.0 - skew_deg)     # 车体系实际方向
    dyaw = 0.0
    u = v = 0.0
    t = 0.0
    stops = 0
    seg_start = 0.0
    seg_len = min(SHIFT_SEG, d) if segments else d
    path = [(0.0, 0.0)]
    res = '完成'
    max_v = 0.0
    step = 0.01

    while u < d - SHIFT_TOL and t < 300:
        # ---- 段末 / 车头歪 / y 偏 触发修正 ----
        # 斜走的 v 预算：本段已走距离 * tan(skew)
        v_free = (u - seg_start) * math.tan(math.radians(skew_deg))
        why = ''
        if segments and d - u > SHIFT_SEG_MIN and u - seg_start > 0.12:
            if u - seg_start >= seg_len - 0.02:
                why = '分段'
            elif abs(math.degrees(dyaw)) > SHIFT_MID_YAW:
                why = '车头歪'
            elif abs(v) > SHIFT_MID_PERP + abs(v_free):
                why = 'y偏'
        if why:
            # 摆正车头 + 按 2x2 解把 v 补掉（一次 12cm 上限，两轮）
            dyaw = math.radians(math.copysign(FIX_YAW_RES, dyaw))
            for _ in range(2):
                if abs(v) <= 0.015:
                    v = math.copysign(FIX_PERP_RES, v) if abs(v) > 1e-6 else 0.0
                    break
                v = math.copysign(max(abs(v) - SHIFT_MID_STEP, 0.0), v)
            stops += 1
            t += 1.8
            seg_start = u
            seg_len = SHIFT_SEG
            path.append((u, v))
            continue

        bad_yaw = math.degrees(dyaw)
        if abs(bad_yaw) > SHIFT_YAW_MAX:
            res = '中止（车头 %.1f°）' % bad_yaw
            break

        world, speed = cmd_of(theta_go, dyaw)
        # 车体方向 -> 目标方向系：world 相对 90° 的偏角就是轨迹斜出去的角度
        du = step * math.cos(world - math.radians(90.0))
        dv = step * math.sin(world - math.radians(90.0))
        u += du
        v += dv
        max_v = max(max_v, abs(v))
        # 车头漂移 + 抖动（抖动用"每米随机量"模拟四轮不同步）
        dyaw += math.radians(k_yaw * step)
        if jitter:
            dyaw += math.radians(rng.gauss(0.0, jitter) * step)
        t += step / max(speed, 0.05)
        path.append((u, v))

    return dict(res=res, u=u, v=v, t=t, stops=stops,
                yaw=math.degrees(dyaw), max_v=max_v, path=path)


def line_fit_maxdev(path):
    """轨迹相对"从起点到终点"这条弦的最大偏离（直线度指标）。"""
    if len(path) < 3:
        return 0.0
    x0, y0 = path[0]
    x1, y1 = path[-1]
    dx, dy = x1 - x0, y1 - y0
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return 0.0
    nx, ny = -dy / n, dx / n
    return max(abs((px - x0) * nx + (py - y0) * ny) for px, py in path)


# ---------------------------------------------------------------- ③ 预算
def test_budget():
    print("③ 段末补位够不够（每段 %.2fm）" % SHIFT_SEG)
    ok = True
    for skew in (3.0, 5.0, 6.0, 8.0):
        need = SHIFT_SEG * math.tan(math.radians(skew))
        fits = need <= SHIFT_MID_STEP
        ok = ok and fits
        print("   SKEW %.0f°：段末 perp %.1fcm，_mid_perp 单步上限 %.0fcm  %s"
              % (skew, need * 100, SHIFT_MID_STEP * 100,
                 '够' if fits else '不够，要分两轮'))
    print("   => %s\n" % ('全部一步到位' if ok else '有档位要两轮（也支持）'))
    return ok


# ---------------------------------------------------------------- ④ 主对比
def main():
    ok1 = test_margin()
    ok3 = test_budget()

    hdr = ("   %-22s %7s %5s %8s %10s %9s"
           % ('走法', '耗时', '停车', '末尾v', '过程max|v|', '超预算弯'))
    rows = {}
    for k_name, k in [('负漂 -2.6°/m（补偿角撞上限）', -K_YAW),
                      ('正漂 +2.6°/m（补偿角不撞）', +K_YAW)]:
        print("④ 2.35m 一口气走完（不分段，最像 A->C 那次）车头%s" % k_name)
        print(hdr)
        for name, skew in [('SKEW=0 顶死限幅(老)', 0.0),
                           ('SKEW=%.0f 斜走(新)' % SHIFT_SKEW, SHIFT_SKEW),
                           ('SKEW=5 斜走(更斜)', 5.0)]:
            r = simulate(d=2.35, skew_deg=skew, segments=False, k_yaw=k)
            rows[(k, skew)] = r
            print("   %-22s %6.1fs %5d %7.1fcm %9.1fcm %8.1fcm  %s"
                  % (name, r['t'], r['stops'], r['v'] * 100,
                     r['max_v'] * 100, line_fit_maxdev(r['path']) * 100,
                     '' if r['res'] == '完成' else r['res']))
        print()

    print("⑤ 同一段，改成分段 + 段末修正（现在的默认）")
    print(hdr)
    for name, skew in [('SKEW=0 顶死限幅(老)', 0.0),
                       ('SKEW=%.0f 斜走(新)' % SHIFT_SKEW, SHIFT_SKEW)]:
        r = simulate(d=2.35, skew_deg=skew, segments=True)
        rows[('seg', skew)] = r
        print("   %-22s %6.1fs %5d %7.1fcm %9.1fcm %8.1fcm  %s"
              % (name, r['t'], r['stops'], r['v'] * 100,
                 r['max_v'] * 100, line_fit_maxdev(r['path']) * 100,
                 '' if r['res'] == '完成' else r['res']))

    old_n = rows[(-K_YAW, 0.0)]
    new_n = rows[(-K_YAW, SHIFT_SKEW)]
    old_p = rows[(+K_YAW, 0.0)]
    new_p = rows[(+K_YAW, SHIFT_SKEW)]
    seg_n = rows[('seg', SHIFT_SKEW)]
    print("\n结论：")
    print("  · 老方案：方向误差 = dyaw 本身（补偿全被 89.95° 裁掉），能吸收的")
    print("    车头漂移只有 0.05°。负漂时末尾偏 %.1fcm%s，正漂时 %.1fcm ——"
          % (old_n['v'] * 100,
             ('，而且 ' + old_n['res']) if old_n['res'] != '完成' else '',
             old_p['v'] * 100))
    print("    同一套代码两种结果，现场'有时成功有时失败'就是这个符号决定的。")
    print("  · 斜走 %.0f° 等于给 dyaw 开了 %.0f° 的容错带宽：|dyaw|<%.0f° 时"
          " 世界方向误差 <0.1°。" % (SHIFT_SKEW, SHIFT_SKEW, SHIFT_SKEW))
    print("    单段 %.2fm 车头漂 %.1f°，带宽是它的 %.1f 倍，段内不漏。"
          % (SHIFT_SEG, SHIFT_SEG * K_YAW,
             SHIFT_SKEW / (SHIFT_SEG * K_YAW)))
    print("    负漂末尾 %.1fcm / 正漂 %.1fcm，两边一致，不再掷骰子。"
          % (new_n['v'] * 100, new_p['v'] * 100))
    print("  · 代价：路程多 %.2f%%（cos%.0f°），段末沿轴补 %.1fcm（_mid_perp"
          " 一步上限 12cm，够）。"
          % ((1 / math.cos(math.radians(SHIFT_SKEW)) - 1) * 100, SHIFT_SKEW,
             SHIFT_SEG * math.tan(math.radians(SHIFT_SKEW)) * 100))
    print("    耗时 %.1fs -> %.1fs，差 %+.2fs（横移速度几乎不变：vy 只少"
          " %.2f%%）。"
          % (old_n['t'], new_n['t'], new_n['t'] - old_n['t'],
             (1 - math.sin(math.radians(90 - SHIFT_SKEW))) * 100))
    print("  · 分段后落点 %.1fcm（老 %.1fcm）：最后一段未修正的预算残留，"
          "收尾 _shift_fix 补掉。" % (seg_n['v'] * 100,
                                       rows[('seg', 0.0)]['v'] * 100))
    return 0 if (ok1 and ok3) else 1


if __name__ == '__main__':
    raise SystemExit(main())
