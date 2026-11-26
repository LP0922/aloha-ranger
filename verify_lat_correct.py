#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_lat_correct.py -- 离线验证 retrace.py 的横移纠偏（不需要 ROS）

场景: 1.0m 宽通道、车身 0.8m，居中是单边净距 10cm。
      车带着 8cm 横向偏移开始走，看三种策略谁活着出来:

    none  纯轨迹复现，不做任何纠偏      -> 1m 通道里的基准线，必撞
    yaw   纯转向居中（retrace 原行为）  -> 斜着走过去吃掉误差
    lat   停车横移纠偏（本次新增）      -> 整车平移，朝向不动

为什么要单独验证"lat":
  转向纠偏是"斜着走一段，拿纵向路程换横向位移"。车身 1.0m 长，
  车头摆 8° 就横向扫出 1.0*sin(8°)=14cm —— 比它要纠的那 8cm 还大。
  换句话说，纠偏动作本身就能把车蹭到墙上，净距一共才 10cm。
  横移不扫掠车身外廓，所以它在同一段通道里的峰值偏移应该明显更小。

跑法: python3 verify_lat_correct.py
"""

import math

CORRIDOR = 1.0
HALF_CAR = 0.40
HALF_WALL = CORRIDOR / 2.0
CLEAR = HALF_WALL - HALF_CAR          # 居中时单边净距 = 0.10

DT = 0.02                             # 50Hz
V_REV = -0.18                         # 倒车（主场景）
V_FWD = 0.18                          # 正向
Y0 = 0.07                             # 主场景初始横向偏移，剩 1.3cm 净距

# ---- retrace.py 的默认参数，改这里就等于改实车行为 ----
TRIGGER = 0.06
TOL = 0.02
LAT_MAX = 0.20
LAT_SPEED = 0.12
YAW_MAX = math.radians(8.0)
COOLDOWN = 1.5
TRIES = 3
WALL_GAIN = 2.0
WALL_DAMP = 0.4
SCALE = 0.4
MAX_WIDTH = 1.60


def body_extent(yaw):
    """车身（1.0 x 0.8）绕中心转 yaw 后，在 y 方向的半投影。

    车长 1.0，所以车头车尾各伸 0.5m；绕中心转 yaw 后它们横向扫出
    0.5*sin(yaw)。这才是"会不会蹭墙"的真判据 —— 只看车身中心偏移
    会漏掉转向纠偏把车头甩到墙上这件事，而那正是原方案的问题所在。
    """
    return 0.5 * abs(math.sin(yaw)) + HALF_CAR * abs(math.cos(yaw))


def collide(y, yaw):
    return abs(y) + body_extent(yaw) >= HALF_WALL


def run(mode, y0=None, yaw0=math.radians(2.0), T=30.0, V=V_REV, bias=0.0,
        trigger=TRIGGER, scale=SCALE, tries_max=TRIES):
    """跑 T 秒。mode: none / yaw / lat。

    bias 是每步额外注入的横向速度，用来模拟舵角标定误差、地面轻微侧倾
    这类"系统性的、靠闭环一直修不完"的偏。
    """
    if y0 is None:
        y0 = Y0
    d = 1.0 if V > 0 else -1.0
    y, yaw = y0, yaw0
    t = 0.0
    lat_t = -99.0
    tries = 0
    n_lat = 0
    hist = [(t, y, yaw)]
    hit = None

    while t < T:
        if collide(y, yaw):
            hit = t
            break

        d_left = HALF_WALL - y
        d_right = HALF_WALL + y
        e_lat = (d_left - d_right) / 2.0        # = -y
        e_yaw = 0.0 - yaw

        width_ok = (d_left + d_right) <= MAX_WIDTH
        need = (mode == 'lat' and abs(e_lat) > trigger and width_ok
                and abs(e_yaw) <= YAW_MAX
                and t - lat_t >= COOLDOWN and tries < tries_max)

        if need:
            # 停车横移：50Hz 闭环走到位
            dist = max(-LAT_MAX, min(LAT_MAX, e_lat))
            sign = 1.0 if dist > 0 else -1.0
            target = abs(dist)
            moved = 0.0
            while moved < target - TOL and t < T:
                remain = target - moved
                if remain > 0.25:
                    v = LAT_SPEED
                elif remain > 0.10:
                    v = max(0.06, LAT_SPEED * 0.45)
                else:
                    v = 0.05
                step = sign * v * DT
                moved += abs(step)
                # 横移沿"车体系 y 轴"走，车身歪了方向也跟着歪一点点
                y += step * math.cos(yaw)
                t += DT
                hist.append((t, y, yaw))
                if collide(y, yaw):
                    hit = t
                    break
            lat_t = t
            tries += 1
            n_lat += 1
            if hit is not None:
                break
            t += 0.15                           # 模式切换的死区
            continue

        gain = WALL_GAIN * (scale if mode == 'lat' else 1.0)
        w = 0.0
        if mode != 'none':
            w = d * gain * e_lat + WALL_DAMP * e_yaw
        yaw += w * DT
        y += V * math.sin(yaw) * DT + bias * DT
        t += DT
        if abs(e_lat) < trigger * 0.5:
            tries = 0
        hist.append((t, y, yaw))

    max_y = max(abs(p[1]) for p in hist)
    max_yaw = max(abs(p[2]) for p in hist)
    sweep = max(abs(p[1]) + body_extent(p[2]) for p in hist)
    return {
        'hist': hist, 'max_y': max_y, 'max_yaw': math.degrees(max_yaw),
        'sweep': sweep, 'hit': hit, 'y_end': y, 'lat': n_lat,
        'time': t,
    }


def verdict(r, corridor_ok=True):
    if r['hit'] is not None:
        return "撞墙 @%.1fs" % r['hit']
    if abs(r['y_end']) < 0.03:
        return "回中(%+.0fcm)" % (r['y_end'] * 100)
    return "未回中(%+.0fcm)" % (r['y_end'] * 100)


def main():
    print("通道 %.1fm / 车身 1.0x%.1fm / 居中净距 %.2fm 每侧" %
          (CORRIDOR, 2 * HALF_CAR, CLEAR))
    print("起始: 横向偏 7cm + 朝向偏 2°（端部只剩 1.3cm 净距）（真实复现时的典型状态：")
    print("      AMCL 给的位置有偏差、车头也不是正对着通道）")
    print()

    print("=== 1. 倒车 %.2f m/s，三种策略 ===" % abs(V_REV))
    print("%-6s %10s %12s %14s %8s" %
          ("策略", "峰值偏移", "最大车身角", "端部最大横向", "结果"))
    print("-" * 58)
    rows = {}
    for mode, label in (('none', '纯轨迹'), ('yaw', '纯转向'), ('lat', '横移')):
        r = run(mode)
        rows[mode] = r
        print("%-6s %9.1fcm %11.1f° %13.1fcm %8s" %
              (label, r['max_y'] * 100, r['max_yaw'],
               r['sweep'] * 100, verdict(r)))

    print()
    print("端部最大横向 = 车身中心偏移 + 0.5m*sin(车身角) + 0.4m*cos，")
    print("它就是车头车尾离墙的距离；超过 %.0fcm 就是已经蹭上了。" %
          (HALF_WALL * 100))
    print()

    print("=== 2. 横移触发阈值敏感性（倒车）===")
    print("%10s %10s %12s %8s" % ("trigger", "峰值偏移", "结果", "横移次"))
    print("-" * 44)
    for trg in (0.03, 0.04, 0.05, 0.06, 0.08, 0.10):
        r = run('lat', trigger=trg)
        print("%9.0fcm %9.1fcm %12s %8d" %
              (trg * 100, r['max_y'] * 100, verdict(r), r['lat']))
    print()
    print("阈值太小 -> 频繁停车横移，走不快，模式切换也多；")
    print("阈值太大 -> 一次攒的偏差超过单次 %0.fcm 上限，要连着纠好几次。" %
          (LAT_MAX * 100))

    print()
    print("=== 3. 转向项降级比例（lat-wall-scale）===")
    print("%8s %10s %10s %12s %8s" %
          ("scale", "峰值偏移", "最大车身角", "结果", "横移次"))
    print("-" * 52)
    for sc in (0.0, 0.2, 0.4, 0.6, 1.0):
        r = run('lat', scale=sc)
        print("%8.1f %9.1fcm %9.1f° %12s %8d" %
              (sc, r['max_y'] * 100, r['max_yaw'], verdict(r), r['lat']))
    print()
    print("0.0 = 横向误差完全不交给转向（只剩阻尼项管朝向），全给横移")
    print("1.0 = 和横移抢着修正同一个误差，看它会不会画龙")

    print()
    print("=== 4. 有系统性偏差（每步 +0.25mm 横向漂移，模拟舵角标定误差）===")
    print("%-6s %10s %12s %10s %8s" %
          ("策略", "峰值偏移", "结果", "末端偏移", "横移次"))
    print("-" * 56)
    for mode, label in (('none', '纯轨迹'), ('yaw', '纯转向'), ('lat', '横移')):
        r = run(mode, bias=0.00025, T=40.0)
        print("%-6s %9.1fcm %12s %9.1fcm %8d" %
              (label, r['max_y'] * 100, verdict(r),
               r['y_end'] * 100, r['lat']))
    print()
    print("这种偏差修不平 —— 横移会一直纠，纠满 --lat-tries 次后放弃，")
    print("之后退给降级的转向项。要看的不是能不能回中，是还能不能活。")

    print()
    print("=== 5. 正向 %.2f m/s ===" % V_FWD)
    print("%-6s %10s %10s %12s %8s" %
          ("策略", "峰值偏移", "端部最大横向", "结果", "横移次"))
    print("-" * 54)
    for mode, label in (('none', '纯轨迹'), ('yaw', '纯转向'), ('lat', '横移')):
        r = run(mode, V=V_FWD, T=30.0)
        print("%-6s %9.1fcm %11.1fcm %12s %7d" %
              (label, r['max_y'] * 100, r['sweep'] * 100, verdict(r), r['lat']))

    print()
    print("=== 6. 贴边起步（偏 9cm，几乎贴着墙，朝向已对正）===")
    print("%-6s %10s %12s %8s" % ("策略", "峰值偏移", "结果", "横移次"))
    print("-" * 42)
    for mode, label in (('yaw', '纯转向'), ('lat', '横移')):
        r = run(mode, y0=0.09, yaw0=0.0, T=30.0)
        print("%-6s %9.1fcm %12s %8d" %
              (label, r['max_y'] * 100, verdict(r), r['lat']))

    print()
    print("=== 7. 通道里遇到开阔处（墙距 3m）时会不会乱挪 ===")
    print("  左右墙距之和超过 --lat-max-width(%.1fm) 就不横移，" %
          MAX_WIDTH)
    r = run('lat', y0=0.05, yaw0=math.radians(4), T=10.0)
    print("  本场景通道宽 %.1fm 全程 < %.1fm -> 横移 %d 次，正常。" %
          (CORRIDOR, MAX_WIDTH, r['lat']))
    print("  仿真里没有房间场景，实车靠这段宽度门槛挡：")
    print("  WallFollower 的量程是 0.15~3.0m，超过 3m 那侧直接返回 None，")
    print("  两侧都量到才会算 e_lat，所以开阔处自然不触发。")

    print()
    print("=" * 58)
    lat_r, yaw_r = rows['lat'], rows['yaw']
    if lat_r['hit'] is not None:
        print("警告: 横移纠偏也撞墙了，别上车，先查参数。")
    elif yaw_r['hit'] is not None:
        print("结论: 纯转向在 1m 通道里 %.1fs 就撞墙（端部 %.1fcm > %.0fcm），"
              % (yaw_r['hit'], yaw_r['sweep'] * 100, HALF_WALL * 100))
        print("      横移纠偏没撞，端部最大 %.1fcm，余 %.1fcm。"
              % (lat_r['sweep'] * 100,
                 (HALF_WALL - lat_r['sweep']) * 100))
    else:
        print("结论: 两者都没撞，但端部 %.1fcm vs %.1fcm（越小越安全）。" %
              (lat_r['sweep'] * 100, yaw_r['sweep'] * 100))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
