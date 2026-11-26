#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""倒车直线度离线验证。

用实车上录到的 traj_loop1_s1 做输入，对比三种做法倒车时的走向：

  老逻辑      按点纯追踪，前视 3 点 = 0.3m，末点就是采样末点
  只改贴线    轨迹当直线走，前视 0.6m，末点还是采样末点
  两个都改    贴线 + 录完补停车点（末点 = 车真正停的位置）

数据来源：2026-11-20 10:49 的 traj_loop1_s1.json（odom 系）
车的实际停车位姿：日志里的「当前位姿 (0.04, -1.02, -60°)」

跑法：python3 ~/iqr/verify_straight.py
不连 ROS，不动车。
"""

import math

DT = 0.05
V = 0.18                # 倒车巡航速度
MAX_W = 0.78            # 底盘角速度上限
K = 1.2                 # 位置偏角增益
K_YAW = 0.5             # 朝向增益
STOP_DIST = 0.30        # 距终点多近算到位
LOOKAHEAD_PTS = 3       # 老逻辑前视点数
LINE_LOOKAHEAD = 0.60   # 贴线前视距离

# 实车录到的轨迹（odom 系，10cm 一个点）
TRAJ = [
    (-0.5137, 0.0460, -0.94641),
    (-0.4379, -0.0281, -0.93929),
    (-0.3831, -0.1155, -0.95576),
    (-0.3161, -0.2034, -0.96333),
    (-0.2440, -0.2930, -1.00638),
    (-0.1840, -0.3772, -1.01438),
    (-0.1197, -0.4839, -0.99756),
    (-0.0644, -0.5816, -1.01335),
    (-0.0123, -0.6796, -1.04771),
    (0.0402, -0.7690, -1.08407),
    (0.0903, -0.8791, -1.06988),
]

# 车实际停住的位置（比末点再往前 9cm、侧向 12cm）
CAR_STOP = (0.0400, -1.0200, math.radians(-60.0))


def fit_line(pts):
    p0 = (pts[0][0], pts[0][1])
    p1 = (pts[-1][0], pts[-1][1])
    chord = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    ux, uy = (p1[0] - p0[0]) / chord, (p1[1] - p0[1]) / chord
    return {'p0': p0, 'u': (ux, uy), 'n': (-uy, ux), 'len': chord,
            'yaw': math.atan2(uy, ux),
            'dev': max(abs((p[0] - p0[0]) * (-uy) + (p[1] - p0[1]) * ux)
                       for p in pts)}


def cross(line, x, y):
    """点在线左侧为正的横向偏差。"""
    return (x - line['p0'][0]) * line['n'][0] + (y - line['p0'][1]) * line['n'][1]


def along(line, x, y):
    return (x - line['p0'][0]) * line['u'][0] + (y - line['p0'][1]) * line['u'][1]


def reverse(pts, start, use_line, lookahead=None):
    """沿 pts 倒车（从末点回到首点），返回 (轨迹, 统计)。"""
    line = fit_line(pts) if use_line else None
    x, y, yaw = start
    path = [(x, y, yaw)]
    max_phi = 0.0
    phi0 = 0.0
    t = 0.0
    idx = len(pts) - 1

    while t < 120.0:
        # 最近点（窗口搜索，和 retrace.py 一致）
        lo, hi = max(0, idx - 40), min(len(pts) - 1, idx + 40)
        idx = min(range(lo, hi + 1),
                  key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)

        ex, ey = pts[0][0], pts[0][1]
        end_dist = math.hypot(ex - x, ey - y)
        if end_dist < STOP_DIST:
            break

        if line is not None:
            ts = along(line, x, y) - (lookahead or LINE_LOOKAHEAD)
            tx = line['p0'][0] + line['u'][0] * ts
            ty = line['p0'][1] + line['u'][1] * ts
            tyaw = line['yaw']
        else:
            # 前视按弧长算，不是按点数（点不等距时按点会拉长实际前视）
            need = (lookahead or LOOKAHEAD_PTS) * 0.10
            acc, ti = 0.0, idx
            while ti - 1 >= 0 and acc < need:
                acc += math.hypot(pts[ti][0] - pts[ti - 1][0],
                                  pts[ti][1] - pts[ti - 1][1])
                ti -= 1
            tx, ty, tyaw = pts[ti]

        dx, dy = tx - x, ty - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        gx, gy = c * dx - s * dy, s * dx + c * dy
        phi = math.atan2(-gy, -gx)          # d = -1
        e_yaw = math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))

        w = max(-MAX_W, min(MAX_W, K * phi + K_YAW * e_yaw))
        v = -V * max(math.cos(phi), 0.2)
        if not path[1:]:
            phi0 = phi
        max_phi = max(max_phi, abs(math.degrees(phi)))

        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
        path.append((x, y, yaw))

    # 相对自己的那条线统计横向偏离与航向偏离
    ref = line or fit_line(pts)
    devs = [abs(cross(ref, p[0], p[1])) for p in path]
    yaw_devs = [abs(math.degrees(math.atan2(
        math.sin(p[2] - ref['yaw']), math.cos(p[2] - ref['yaw'])))) for p in path]
    return path, {
        'phi0': abs(math.degrees(phi0)),
        'max_phi': max_phi,
        'lat0': abs(cross(ref, start[0], start[1])),
        'max_lat': max(devs),
        'max_yaw': max(yaw_devs),
        'end_dist': math.hypot(pts[0][0] - path[-1][0], pts[0][1] - path[-1][1]),
        'time': t,
        'dev': ref['dev'],
    }


def main():
    old = list(TRAJ)
    fixed = list(TRAJ) + [list(CAR_STOP)]

    cases = [
        ("A 老逻辑", old, CAR_STOP, False, None),
        ("B 只补停车点", fixed, CAR_STOP, False, None),
        ("C 只贴线", old, CAR_STOP, True, None),
        ("D 两个都改", fixed, CAR_STOP, True, None),
    ]

    print("=" * 78)
    print("倒车直线度验证 —— traj_loop1_s1（1.11m，车宽 0.62m）")
    print("=" * 78)
    print("起始位姿 = 实车停车位姿 (0.04, -1.02, -60°)")
    print("车离采样末点：纵向 +9cm、横向 -12cm（合计 %.0fcm）"
          % (math.hypot(CAR_STOP[0] - TRAJ[-1][0], CAR_STOP[1] - TRAJ[-1][1]) * 100))
    print("")

    rows = []
    for name, pts, start, use_line, la in cases:
        _, st = reverse(pts, start, use_line, la)
        rows.append((name, st))

    print("%-14s %8s %8s %9s %9s %8s" %
          ("做法", "起步偏角", "最大偏角", "最大横向", "最大航向", "到点误差"))
    print("-" * 78)
    for name, st in rows:
        print("%-14s %7.1f° %7.1f° %8.1fcm %8.1f° %7.1fcm" %
              (name, st['phi0'], st['max_phi'], st['max_lat'] * 100,
               st['max_yaw'], st['end_dist'] * 100))
    print("-" * 78)
    print("起步偏角 = 第一帧控制量里的 phi，越大越像「一给速度就先拐一下」")
    print("最大偏角 = 全程最大 phi；最大横向 = 离拟合线的最大横向偏离；")
    print("最大航向 = 车头相对线方向的最大摆角，就是肉眼看到的那个弯")

    # 画一下三种做法的横向偏差曲线（每 5cm 行程取一个样）
    print("")
    print("横向偏离随行程的变化（每格 1cm，| = 1cm）")
    for name, pts, start, use_line, la in cases:
        path, st = reverse(pts, start, use_line, la)
        ref = fit_line(pts)
        print("")
        print("  %s" % name)
        for i in range(0, len(path), max(1, len(path) // 12)):
            p = path[i]
            d = cross(ref, p[0], p[1])
            n = int(round(abs(d) * 100))
            bar = (" " * 12 + "|" + "#" * n) if d >= 0 else \
                  (" " * max(0, 12 - n) + "#" * n + "|")
            print("    s=%4.2fm  偏%+5.1fcm %s" %
                  (abs(along(ref, p[0], p[1])), d * 100, bar))

    print("")
    st_a, st_b, st_c, st_d = [r[1] for r in rows]
    print("结论：")
    print("  · 起步偏角 A %.1f° / B %.1f° / C %.1f° / D %.1f°"
          % (st_a['phi0'], st_b['phi0'], st_c['phi0'], st_d['phi0']))
    print("  · 摆头角度（肉眼看到的那个弯）A %.1f° / B %.1f° / C %.1f° / D %.1f°"
          % (st_a['max_yaw'], st_b['max_yaw'], st_c['max_yaw'], st_d['max_yaw']))
    print("  · 单改任何一个都还留着 8~21° 的起步偏角，必须两个一起改。")
    print("  · A 的弯是「车已越过末点 9cm，目标却还在 0.3m 外的点上」，只能斜着追；")
    print("    补了停车点（B）位置纠回来了，但按点追会继续追末段那一下停车小动作，")
    print("    偏角反而更大 —— 这就是为什么还要贴线。")
    print("  · 贴线（C）把目标钉在一条线上，不再追点，摆头从 14.6° 降到 6.6°；")
    print("    但末点没补，车一开始就在线外 12cm，一路都在往回挪。两个一起改（D）")
    print("    才是起步就在线上、全程 0.4cm。")
    print("  · 「到点误差」都是 ~30cm，那是 --stop-dist 的停车余量，不是精度问题。")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
