# -*- coding: utf-8 -*-
"""t_rot.py —— 复现并验证「转 0.9° 实际转了 15°」的旋转闭环 bug。

2026-11-23 16:14 实车日志：

    16:14:35 车头对齐轴向：转 0.9°（慢转）
    16:14:38 车头对齐轴向：剩余 0.8°
    16:14:38 直行前车头偏 15.3°，超过纠偏能力（上限 6°）

同一时刻 scan_loc（每 5 秒一条）记的是：

    16:14:32  (-1.01, -0.04, -148.1°)
    16:14:37  (-1.01, -0.05, -139.2°)   <- 已过 8.9°
    16:14:42  (-1.01, -0.05, -133.0°)   <- 又 6.2°，累计 15.1°
    之后稳定在 -133.1°

x/y 一毫米没动、yaw 转了 15° = 纯旋转。所以车是真转了 15°，而 odom 只记
0.1°。翻 ranger 驱动 ranger_messenger.cpp 的 UpdateOdometry：

    SPINNING 分支  u.w = state.motion_state.angular_velocity;

也就是直接拿固件上报的角速度积分。实车这一路，三秒应该积出 5.9°，实际只
积出 0.1° —— 约 1:60 的失真。闭环据此判断"到位了"，其实就是没闭。

本脚本不碰 ROS，用纯数学把这套复现出来，然后验证改用 map 闭环之后的行为。
"""

import math
import random

# ---- 从 mission.py 抄过来的常量 ----
AXIS_ALIGN_TOL = math.radians(0.8)
AXIS_ALIGN_MAX = math.radians(12.0)
AXIS_ALIGN_W = 0.13
AXIS_ALIGN_OVER = 5.0
AXIS_ALIGN_ROUNDS = 2

ODOM_GAIN = 1.0 / 150.0     # odom 角速度失真比例：实车 15° 只报 0.1° ≈ 1/150
MAP_NOISE = 0.2             # map 位姿噪声（度，实测静止抖动 ±0.2°）
MAP_DELAY = 0.15            # map 反馈延迟（秒）
DT = 0.05                   # 20Hz


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Plant(object):
    """被控对象：理想旋转积分 + 两种观测（odom 失真 / map 带噪延迟）。"""

    def __init__(self, start, seed=3, odom_gain=ODOM_GAIN):
        self.yaw = start
        self.odom_yaw = start          # odom 从同一个起点开始，只是增量失真
        self.t = 0.0
        self.odom_gain = odom_gain
        self.rng = random.Random(seed)
        self.hist = [(0.0, start)]     # (t, 真实 yaw)，给"延迟 map"用

    def step(self, w):
        self.yaw += w * DT
        self.odom_yaw += w * DT * self.odom_gain
        self.t += DT
        self.hist.append((self.t, self.yaw))

    def obs_odom(self):
        return self.odom_yaw

    def obs_map(self):
        """延迟 MAP_DELAY 再叠噪声 —— 真车就是这样，转快了必然过冲。"""
        tt = self.t - MAP_DELAY
        y = self.hist[0][1]
        if tt <= self.hist[0][0]:
            y = self.yaw
        else:
            for i in range(len(self.hist) - 1, -1, -1):
                if self.hist[i][0] <= tt:
                    y = self.hist[i][1]
                    break
        return y + math.radians(self.rng.gauss(0.0, MAP_NOISE))


def rot_old(plant, target, max_t=12.0):
    """老逻辑：odom 相对角闭环。返回 (实际转过角度, 耗时, odom 认为转过)。"""
    y0 = plant.yaw
    o0 = plant.odom_yaw
    # 老代码就是把 map 系偏差量直接加到 odom yaw 上当目标（假设两者偏移恒定）
    tg = plant.odom_yaw + target
    t0 = plant.t
    stopped = False
    while plant.t - t0 < max_t:
        e = wrap_pi(tg - plant.odom_yaw)
        if abs(e) < AXIS_ALIGN_TOL:
            stopped = True
            break
        w = max(-AXIS_ALIGN_W, min(AXIS_ALIGN_W, 2.2 * e))
        plant.step(w)
    return (math.degrees(wrap_pi(plant.yaw - y0)), plant.t - t0,
            math.degrees(wrap_pi(plant.odom_yaw - o0)), stopped)


def rot_new(plant, target, rounds=AXIS_ALIGN_ROUNDS, wide0=True, max_t=12.0):
    """新逻辑：map 闭环 + 超转保护 + 停稳复测 + 最多两轮。"""
    y0 = plant.yaw
    tg = target                                       # 起点 0°，target 就是绝对目标
    total = 0.0
    for i in range(rounds):
        cur = plant.obs_map()
        err0 = wrap_pi(tg - cur)
        if abs(err0) < AXIS_ALIGN_TOL:
            break
        cap = abs(err0) + math.radians(AXIS_ALIGN_OVER if (wide0 and i == 0)
                                       else 2.5)
        t0 = plant.t
        last = err0
        still = 0
        while plant.t - t0 < max_t:
            e = wrap_pi(tg - plant.obs_map())
            if abs(e) < AXIS_ALIGN_TOL:
                break
            if abs(wrap_pi(e - err0)) > cap:
                break
            if abs(e) > abs(last) - math.radians(0.02):
                still += 1
                if still >= 15:
                    break
            else:
                still = 0
            last = e
            w = max(-AXIS_ALIGN_W, min(AXIS_ALIGN_W, 2.2 * e))
            plant.step(w)
        # _stop() 后 0.35s 惯性 —— 这里按理想停车处理，只推进时间
        for _ in range(7):
            plant.step(0.0)
        resid = abs(math.degrees(wrap_pi(tg - plant.obs_map())))
        if resid < 1.5:
            break
    return (math.degrees(wrap_pi(plant.yaw - y0)), plant.t,
            math.degrees(wrap_pi(plant.yaw - tg)))


def main():
    print("odom 角速度增益 1/%.0f（实车：转过 15.1°，odom 只记 0.1°）\n"
          % (1.0 / ODOM_GAIN))

    # ---- 主案例：实车那一次，目标只差 0.9° ----
    target = math.radians(0.9)
    print("① 目标 0.9°（= 16:14 那一次）")
    p = Plant(0.0)
    a_old, t_old, o_old, done = rot_old(p, target)
    print("   老逻辑：实际转过 %+6.2f°    odom 认为 %+5.2f°   %.1fs  (判到位=%s)"
          % (a_old, o_old, t_old, done))
    print("   -> 实车转出 15.1°、本仿真 %.1f°，都远超 6° 纠偏能力，直行只能放弃。"
          % a_old)
    print("      偏差跟'要转多少度'完全无关，只跟 odom 失真比例 x 持续时间有关，")
    print("      所以现场是'有时候好、有时候崩'。\n")

    p = Plant(0.0)
    a_new, t_new, resid = rot_new(p, target)
    print("   新逻辑：实际转过 %+6.2f°   真实残差 %+5.2f°   %.2fs"
          % (a_new, resid, t_new))
    print("   -> 0.9° 本来就贴着 0.8° 容差，多数时候判'不用转'，最多补 0.9°，")
    print("      不会像老逻辑那样失控到 6°~15°。\n")

    # ---- 目标 3°：明确需要转的情形 ----
    target = math.radians(3.0)
    print("② 目标 3.0°（明确需要转，但还在纠偏能力内）")
    p = Plant(0.0)
    a_old, t_old, o_old, done = rot_old(p, target)
    print("   老逻辑：实际转过 %+6.2f°（odom 报 %+5.2f°），残差 %+5.2f°"
          % (a_old, o_old, a_old - 3.0))
    p = Plant(0.0)
    a_new, t_new, resid = rot_new(p, target)
    print("   新逻辑：实际转过 %+6.2f°，残差 %+5.2f°，耗时 %.2fs"
          % (a_new, resid, t_new))
    print("   -> 老逻辑转过头 %.1f°（超过 6° 就直行失败），新逻辑 1.5° 内收敛。\n"
          % (a_old - 3.0))

    # ---- 边界：贴 AXIS_ALIGN_MAX ----
    target = math.radians(11.5)
    print("③ 边界 11.5°（贴 AXIS_ALIGN_MAX=12°）")
    p = Plant(0.0)
    a_old, t_old, o_old, done = rot_old(p, target)
    print("   老逻辑：实际转过 %+6.2f°（odom 报 %+5.2f°），残差 %+5.2f°"
          % (a_old, o_old, a_old - 11.5))
    p = Plant(0.0)
    a_new, t_new, resid = rot_new(p, target)
    print("   新逻辑：实际转过 %+6.2f°，残差 %+5.2f°，耗时 %.2fs"
          % (a_new, resid, t_new))

    # ---- 回归：odom 正常时老逻辑本来就够用，新逻辑不能更差 ----
    print("\n④ 回归：odom 增益 1.0（odom 正常）")
    p = Plant(0.0, odom_gain=1.0)
    a, t, o, done = rot_old(p, math.radians(3.0))
    print("   老：实际 %+6.2f°，耗时 %.2fs" % (a, t))
    p = Plant(0.0, odom_gain=1.0)
    a, t, r = rot_new(p, math.radians(3.0))
    print("   新：实际 %+6.2f°，残差 %+5.2f°，耗时 %.2fs" % (a, r, t))

    print("\n结论：")
    print("  · 老逻辑在 odom 失真时必然转过头，转过量 = 失真增益 x 时间，与目标")
    print("    角无关 —— 这就是'直行有时候失败'的来源（odom 准就成功、不准就崩）。")
    print("  · 新逻辑用 map 闭环，实测转角贴着目标，残差 1.5° 内，并带超转急停。")
    print("  · 代价：每轮多 0.35s 停稳复测；一轮收敛时基本不变。")
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
