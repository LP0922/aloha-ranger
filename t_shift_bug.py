#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_shift_bug.py —— 复现 2026-11-23 A->C 横移多走 0.3m 的成因，并验证修复。

不依赖 ROS、不发话题、车不动。把 Shifter.run 的判定/指令序列按同样公式
搬成纯数学，喂一个"odom 侧移低估 6% + 车头歪 2.3°"的假底盘，对比两套判据。

实测（~/.ros/log/webui.log 14:36:42~14:37:02）：
  指令 1.198m / 0.16m/s，耗时 20.0s
  odom 报 1.421m，map(scan_loc) 实测位移 1.509m，落点差 0.32m
  14:36:49 打印"横移中车头歪了 3.0°"

成因链（三条叠在一起）：
  1) theta_cmd = theta - dyaw 想把"车头歪了"补掉，但正侧移时 |theta-dyaw|
     已经 >90°，被 max_steer_angle_parallel(89.95°) 截断。车头歪 2.3° 后，
     世界系实际方向偏 3.1°，每米横移产生 5.4cm 的纵向(perp)漂移。
  2) 到位判据是 `remain<=TOL AND |perp|<=PERP_TOL`，perp 单向长到 6cm 以上，
     这个 AND 永远不成立 —— 明明 remain 早到 0 了，循环还在跑。
  3) 兜底 `progress > d+0.30` 就成了实际停车条件，于是多走 30cm。

用法：
    python3 t_shift_bug.py
"""
import math

# ---- 参数，与 mission.py 顶部一致 ----
SHIFT_SPEED = 0.16
SHIFT_SLOW = 0.06
SHIFT_CREEP = 0.04
SHIFT_TOL = 0.03
SHIFT_PERP_TOL = 0.015

# 实测：map 1.509 / odom 1.421 → odom 是真实的 0.9417 倍
ODOM_K = 0.9417
DT = 0.05
D_TARGET = 1.198
THETA = math.radians(-90.0)   # 与实车一致：日志"方向 -90.0°"


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def simulate(legacy, lim_deg=89.5, dyaw_deg=2.3, dyaw_time=6.0, tries=0):
    """跑一次横移。legacy=True 用旧判据；tries>0 模拟停车后 map 复测补位。"""
    lim = math.radians(lim_deg)
    rx = ry = 0.0          # 真实位置（yaw0 系）
    ox = oy = 0.0          # odom 认为的位置
    t = 0.0

    while t < 90.0:
        # ---- 用 odom 算进度（和 Shifter 里完全一致）----
        # 通用投影（theta 可以是 ±90° 之外的方向）
        progress = ox * math.cos(THETA) + oy * math.sin(THETA)
        perp = -ox * math.sin(THETA) + oy * math.cos(THETA)
        remain = D_TARGET - progress

        if legacy:
            if remain <= SHIFT_TOL and abs(perp) <= SHIFT_PERP_TOL:
                break
            if progress > D_TARGET + 0.30:
                break
        else:
            if remain <= SHIFT_TOL:
                break
            if progress > D_TARGET + 0.08:
                break

        if remain > 0.25:
            v = SHIFT_SPEED
        elif remain > 0.10:
            v = SHIFT_SLOW
        else:
            v = SHIFT_CREEP

        # ---- 车头歪角（PARALLEL 不能边移边转，歪了就是歪着走）----
        dyaw = math.radians(dyaw_deg) * min(1.0, t / dyaw_time)

        # ---- theta_cmd = theta - dyaw，再卡 ±lim ----
        theta_cmd = clamp(THETA - dyaw, -lim, lim)
        # 世界系实际方向 = 车头歪角 + 车体系指令
        world = dyaw + theta_cmd

        rx += v * math.cos(world) * DT
        ry += v * math.sin(world) * DT
        ox += v * math.cos(world) * DT * ODOM_K
        oy += v * math.sin(world) * DT * ODOM_K
        t += DT

    # ---- 停车后 map 复测补位（_shift_fix：按真实残差再走，单次 ≤12cm）----
    tx, ty = D_TARGET * math.cos(THETA), D_TARGET * math.sin(THETA)
    for _ in range(tries):
        ex, ey = tx - rx, ty - ry
        gap = math.hypot(ex, ey)
        if gap <= 0.025:
            break
        if gap > 0.30:            # _shift_fix 直接拒绝
            break
        step = min(gap, 0.12)
        # 补位也是 odom 闭环：想走 step，实际走 step/ODOM_K
        real = step / ODOM_K
        rx += ex / gap * real
        ry += ey / gap * real
        t += real / SHIFT_CREEP

    miss = math.hypot(rx - tx, ry - ty)
    return dict(t=t, odom=math.hypot(ox, oy), real=math.hypot(rx, ry), miss=miss)


def line(tag, r):
    print("  %-26s 耗时 %5.1fs | odom 报 %.3fm | 实际 %.3fm | 落点差 %+.3fm"
          % (tag, r['t'], r['odom'], r['real'], r['miss']))


if __name__ == '__main__':
    print("目标 %.3fm，速度 %.2f/%.2f/%.2f，odom 侧移比例 %.3f"
          % (D_TARGET, SHIFT_SPEED, SHIFT_SLOW, SHIFT_CREEP, ODOM_K))
    print("实车：20.0s / odom 1.421 / map 1.509 / 落点差 0.32\n")

    print("① 旧代码（remain AND perp；保护线 +0.30；车头歪 2.3°）")
    line("clamp 89.5°", simulate(True, 89.5))
    print("   → 复现：多走的正是那条 +0.30 兜底线\n")

    print("② 只改判据（remain 到容差就停），clamp 不动")
    line("歪 2.3° / clamp 89.5°", simulate(False, 89.5))
    line("车头正 / clamp 89.5°", simulate(False, 89.5, dyaw_deg=0.0))
    print("   → 不再蹭 30cm；但车头歪 2.3° 仍会斜着走出一截\n")

    print("③ 判据 + clamp 89.9°")
    line("歪 2.3° / clamp 89.9°", simulate(False, 89.9))
    line("车头正 / clamp 89.9°", simulate(False, 89.9, dyaw_deg=0.0))
    print("   → clamp 放宽只救 1cm 级的固有漂移，大头还是歪头\n")

    print("④ 判据 + clamp 89.9° + 停车后 map 复测补位（新增 _shift_fix）")
    line("歪 2.3° + 补 1 次", simulate(False, 89.9, tries=1))
    line("车头正 + 补 1 次", simulate(False, 89.9, dyaw_deg=0.0, tries=1))
    print("   → 落点进 2.5cm\n")
    print("结论：判据是放大器，歪头是源头。判据修好 = 不再多走 30cm；")
    print("      歪头还得靠横移前严格摆正（AXIS_ALIGN_TOL）+ 复测补位兜底。")
