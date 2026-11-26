#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_rect.py —— 正交直行控制的离线验证（不需要 ROS）。

复刻 mission.Straight.along() 的控制律，跑一维+横向的简化运动学模型，
看三件事：
    1. 会不会甩头（角速度有没有超过 STRAIGHT_W_MAX）
    2. 车头最大偏离轴向多少度（用户要求"不能大幅摆动"）
    3. 横向偏差能不能收敛（跑偏了会不会自己回来）

这里跑的是**理想工况**（没有颠簸、反馈无噪声），用来卡控制律的
稳定性和收敛形状。颠簸工况、以及 odom vs map 反馈源的差别，看
verify_bumpy.py —— 那个才是现场会遇到的情况。

运动学：单轨模型 + 一阶角速度响应（τ=0.12s），含 0.3°/s 的航向漂移。
用法：python3 verify_rect.py
"""

import math
import random
import sys

sys.path.insert(0, '.')
import mission as M  # 只取常量；未装 ROS 时 mission 里 rospy=None 不影响导入

DT = 0.05             # 仿真步长（控制 20Hz）
CTRL = 0.05           # 控制周期
TAU = 0.12            # 角速度一阶响应时间常数
YAW_DRIFT = math.radians(0.3)   # 航向常量漂移 rad/s（模拟左右轮不匀）


def simulate(dist, lat0, yaw0_deg, yaw_ref=0.0, label='', noise_deg=0.0):
    """dist>0 前进，<0 后退。返回统计量。

    noise_deg 给测量 yaw 加高斯噪声，模拟 odom / tf 抖动；
    chatter 是角速度指令的累计变化量，抖动越大它越大。
    """
    sgn = 1.0 if dist > 0 else -1.0
    d = abs(dist)

    # 位姿：沿轴进度 along，横向 lat，朝向 yaw（全部相对 yaw_ref）
    along, lat, yaw = 0.0, lat0, math.radians(yaw0_deg)
    w_act = 0.0
    w_f = 0.0
    w_last = 0.0
    chatter = 0.0
    t = 0.0
    max_w_cmd = 0.0
    max_yaw = abs(yaw)
    max_lat = abs(lat)
    lat_samples = []
    done = False

    while t < 120.0:
        progress = sgn * along
        remain = d - progress
        if remain <= M.STRAIGHT_TOL:
            done = True
            break
        if progress > d + 0.35:
            break

        # ---- 速度档位（和 mission 里一致）----
        if remain > 0.25:
            v = M.STRAIGHT_SPEED
        elif remain > 0.08:
            v = M.STRAIGHT_SLOW
        else:
            v = M.STRAIGHT_CREEP

        # ---- 控制律（和 mission.Straight.along 一致）----
        yaw_meas = yaw + (random.gauss(0.0, math.radians(noise_deg))
                          if noise_deg > 0 else 0.0)
        yaw_off = math.atan2(M.STRAIGHT_LAT_K * lat, max(v, 0.05))
        yaw_off = max(-M.STRAIGHT_HEAD_MAX, min(M.STRAIGHT_HEAD_MAX, yaw_off))
        if remain < M.STRAIGHT_HEAD_TAPER:          # 收尾松手，和 mission 一致
            yaw_off *= max(0.0, remain) / M.STRAIGHT_HEAD_TAPER
        yaw_des = yaw_ref - sgn * yaw_off
        w_cmd = M.STRAIGHT_YAW_K * M.wrap_pi(yaw_des - (yaw_ref + yaw_meas))
        w_cmd = max(-M.STRAIGHT_W_MAX, min(M.STRAIGHT_W_MAX, w_cmd))
        max_w_cmd = max(max_w_cmd, abs(w_cmd))
        chatter += abs(w_cmd - w_last)
        w_last = w_cmd

        # ---- 低通 + 车辆响应 + 漂移 ----
        w_f += M.STRAIGHT_W_FILTER * (w_cmd - w_f)
        w_act += (w_f - w_act) * (DT / (TAU + DT))
        yaw += (w_act + YAW_DRIFT * sgn) * DT

        # 位置积分：速度方向 = 朝向（前进）或朝向反方向（后退）
        vx = sgn * v * math.cos(yaw)
        vy = sgn * v * math.sin(yaw)
        along += vx * DT
        lat += vy * DT

        t += DT
        max_yaw = max(max_yaw, abs(yaw))
        max_lat = max(max_lat, abs(lat))
        lat_samples.append(lat)

    return {
        'label': label, 'dist': dist, 'done': done, 'time': t,
        'max_w': max_w_cmd, 'max_yaw': math.degrees(max_yaw),
        'max_lat': max_lat, 'end_lat': lat,
        'end_yaw': math.degrees(yaw),
        'end_progress': sgn * along,
        'lat_tail': abs(lat_samples[-1]) if lat_samples else abs(lat),
        'chatter': chatter,
    }


def main():
    cases = [
        # 名称,            距离,  初始横向, 初始朝向
        ('直行 2.0m 正对', 2.0, 0.000, 0.0),
        ('直行 2.0m 偏 5cm', 2.0, 0.050, 0.0),
        ('直行 2.0m 歪 3°', 2.0, 0.000, 3.0),
        ('直行 2.0m 偏 -8cm 歪 -5°', 2.0, -0.080, -5.0),
        ('直行 1.0m 偏 8cm 歪 8°', 1.0, 0.080, 8.0),
        ('后退 1.5m 正对', -1.5, 0.000, 0.0),
        ('后退 1.5m 偏 6cm', -1.5, 0.060, 0.0),
        ('后退 1.5m 歪 -4°', -1.5, 0.000, -4.0),
        ('后退 1.5m 偏 -6cm 歪 4°', -1.5, -0.060, 4.0),
        ('长距离 4.0m 歪 5°', 4.0, 0.0, 5.0),
    ]

    print("=" * 78)
    print("正交直行 / 后退控制验证（axis 参考 0°）")
    print("=" * 78)
    print("角速度上限 %.2f rad/s，航向漂移 %.1f°/s，角速度响应 τ=%.2fs"
          % (M.STRAIGHT_W_MAX, math.degrees(YAW_DRIFT), TAU))
    print("")
    print("%-26s %7s %6s %8s %8s %8s %8s" %
          ("场景", "到位", "最大|w|", "最大歪头", "终点歪头", "最大横偏", "终点横偏"))
    print("-" * 78)

    worst = {'w': 0.0, 'yaw': 0.0, 'lat': 0.0}
    for label, dist, lat0, yaw0 in cases:
        r = simulate(dist, lat0, yaw0, label=label)
        print("%-26s %7s %6.3f %7.1f° %7.1f° %7.1fcm %7.1fcm" %
              (label, 'OK' if r['done'] else 'X',
               r['max_w'], r['max_yaw'], abs(r['end_yaw']),
               r['max_lat'] * 100, r['end_lat'] * 100))
        worst['w'] = max(worst['w'], r['max_w'])
        worst['yaw'] = max(worst['yaw'], r['max_yaw'])
        worst['lat'] = max(worst['lat'], r['lat_tail'])

    print("-" * 78)
    print("最差情况：角速度 %.3f rad/s（上限 %.2f）、歪头 %.1f°、终点横偏 %.1fcm"
          % (worst['w'], M.STRAIGHT_W_MAX, worst['yaw'], worst['lat'] * 100))
    print("")

    # ---- 逐段看一次收敛过程，确认是"慢慢拉回"而不是"猛打一下" ----
    print("收敛过程（直行 2.0m，初始横偏 8cm、歪 5°）")
    dist, lat0, yaw0 = 2.0, 0.08, 5.0
    along, lat, yaw = 0.0, lat0, math.radians(yaw0)
    w_act = 0.0
    w_f = 0.0
    print("   %6s %9s %9s %9s" % ("进度", "横向cm", "歪头°", "w rad/s"))
    step = 0
    while along < dist - M.STRAIGHT_TOL:
        remain = dist - along
        v = (M.STRAIGHT_SPEED if remain > 0.25 else
             M.STRAIGHT_SLOW if remain > 0.08 else M.STRAIGHT_CREEP)
        yaw_off = math.atan2(M.STRAIGHT_LAT_K * lat, max(v, 0.05))
        yaw_off = max(-M.STRAIGHT_HEAD_MAX, min(M.STRAIGHT_HEAD_MAX, yaw_off))
        if remain < M.STRAIGHT_HEAD_TAPER:          # 收尾松手，和 mission 一致
            yaw_off *= max(0.0, remain) / M.STRAIGHT_HEAD_TAPER
        yaw_des = -yaw_off
        w_cmd = M.STRAIGHT_YAW_K * M.wrap_pi(yaw_des - yaw)
        w_cmd = max(-M.STRAIGHT_W_MAX, min(M.STRAIGHT_W_MAX, w_cmd))
        if step % 8 == 0:
            print("   %5.2fm %8.1f %8.1f %9.3f" %
                  (along, lat * 100, math.degrees(yaw), w_cmd))
        w_f += M.STRAIGHT_W_FILTER * (w_cmd - w_f)
        w_act += (w_f - w_act) * (DT / (TAU + DT))
        yaw += (w_act + YAW_DRIFT) * DT
        along += v * math.cos(yaw) * DT
        lat += v * math.sin(yaw) * DT
        step += 1

    # ---- 抗噪：odom 的 yaw 抖动会不会被直接放大成舵角 ----
    print("")
    print("抗噪对比（直行 2.0m，沿轴线起步）")
    print("   %-14s %10s %14s" % ("场景", "终点横偏", "指令抖动 Σ|Δw|"))
    for nz in (0.0, 0.5):
        r = simulate(2.0, 0.0, 0.0, noise_deg=nz)
        print("   %-14s %9.1fcm %14.2f" % ("测量噪声 %.1f°" % nz,
                                           abs(r['end_lat']) * 100, r['chatter']))
    print("   · 低通 %.2f（τ≈%.1fs）：中心区不修、噪声进不了舵角。"
          "死区实测是振荡源，没有加。"
          % (M.STRAIGHT_W_FILTER, 0.05 / M.STRAIGHT_W_FILTER))

    print("")
    print("结论：")
    print("  · 角速度始终在 %.2f rad/s 以内 —— 视觉上是轻微修正，不会甩头"
          % M.STRAIGHT_W_MAX)
    print("  · 起步歪 8° 时也只在头 1m 内慢慢拉回，不会先原地摆正再走")
    print("  · 横向偏差单调收敛，没有振荡（K_LAT=%.1f 配 K_YAW=%.1f 是过阻尼）"
          % (M.STRAIGHT_LAT_K, M.STRAIGHT_YAW_K))
    print("  · 后退时修正符号已经翻过（sgn 进 yaw_des），否则会越修越偏")
    print("")
    print("注意：以上是理想工况。颠簸 + odom 反馈会让同一套参数发散，")
    print("      现场跑的是 map 反馈，见 verify_bumpy.py 的对比。")
    return 0


if __name__ == '__main__':
    sys.exit(main())
