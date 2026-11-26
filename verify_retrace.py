#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_retrace.py -- 离线验证 retrace.py 的倒车控制律（不需要 ROS）

把 retrace.py 里的控制律原样搬过来，配一个差速车运动学模型，
让车从一条 S 形轨迹的终点出发，"倒着"走回起点，看能不能跟上。

只验证三件事：
  1. 符号对不对（linear.x 取负是不是真的往车尾方向走）
  2. 会不会发散
  3. 最终位置误差有多大

跑法: python3 verify_retrace.py
"""

import math

# ---- 与 retrace.py 保持一致的参数 ----
SPEED = 0.18
K_PHI = 1.8
K_YAW = 0.5
LOOKAHEAD = 3
STOP_DIST = 0.30
DT = 0.05          # 20Hz
MAX_OMEGA = 0.78


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def make_traj():
    """生成一条 S 形轨迹：先直行，左拐，再右拐回正。"""
    pts = []
    x, y, yaw = 0.0, 0.0, 0.0
    step = 0.02
    # 段1 直行 2m
    for _ in range(int(2.0 / step)):
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        pts.append((x, y, yaw))
    # 段2 左拐 40°（半径 1.2m）
    for _ in range(int(math.radians(40) / 0.01)):
        yaw += 0.01
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        pts.append((x, y, yaw))
    # 段3 直行 3m
    for _ in range(int(3.0 / step)):
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        pts.append((x, y, yaw))
    # 段4 右拐 40° 回正
    for _ in range(int(math.radians(40) / 0.01)):
        yaw -= 0.01
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        pts.append((x, y, yaw))
    # 段5 直行 2m
    for _ in range(int(2.0 / step)):
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        pts.append((x, y, yaw))
    return pts


def downsample(pts, min_step=0.10):
    """按 0.1m 抽稀，和 record 的做法一致。"""
    out = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= min_step:
            out.append(p)
    if out[-1] != pts[-1]:
        out.append(pts[-1])
    return out


def simulate(traj, start_offset=(0.0, 0.0, 0.0), max_steps=6000):
    """从轨迹末端倒着走回起点。返回 (结束位置, 步数, 轨迹记录, 最大横向误差)。"""
    # 起点：轨迹最后一点（可加扰动，模拟记录末端和实际位置有偏差）
    tx, ty, tyaw = traj[-1]
    x = tx + start_offset[0]
    y = ty + start_offset[1]
    yaw = tyaw + start_offset[2]

    idx = len(traj) - 1
    path = [(x, y, yaw)]
    max_lat = 0.0

    for step in range(max_steps):
        # 找最近点（窗口 ±40，和脚本一致）
        lo, hi = max(0, idx - 40), min(len(traj) - 1, idx + 40)
        idx = min(range(lo, hi + 1),
                  key=lambda i: (traj[i][0] - x) ** 2 + (traj[i][1] - y) ** 2)

        tgt_idx = max(0, idx - LOOKAHEAD)
        gx_w, gy_w, gyaw = traj[tgt_idx]

        end_dist = math.hypot(traj[0][0] - x, traj[0][1] - y)
        if tgt_idx == 0 and end_dist < STOP_DIST:
            return (x, y, yaw), step, path, max_lat

        dx, dy = gx_w - x, gy_w - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        gx = c * dx - s * dy
        gy = s * dx + c * dy
        phi = math.atan2(-gy, -gx)
        e_yaw = wrap_pi(gyaw - yaw)

        # 横向误差（到最近轨迹点的垂直距离），仅为统计
        np_ = traj[idx]
        lat = math.hypot(np_[0] - x, np_[1] - y)
        max_lat = max(max_lat, lat)

        w = max(-MAX_OMEGA, min(MAX_OMEGA, K_PHI * phi + K_YAW * e_yaw))
        v = -SPEED * max(math.cos(phi), 0.2)

        # 差速车运动学积分
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap_pi(yaw + w * DT)
        path.append((x, y, yaw))

    return (x, y, yaw), max_steps, path, max_lat


def main():
    raw = make_traj()
    traj = downsample(raw)
    length = sum(math.hypot(traj[i + 1][0] - traj[i][0],
                            traj[i + 1][1] - traj[i][1])
                 for i in range(len(traj) - 1))
    print("轨迹: %d 点, 总长 %.2f m" % (len(traj), length))
    print("起点 (%.2f, %.2f, %.1f°)  终点 (%.2f, %.2f, %.1f°)"
          % (traj[0][0], traj[0][1], math.degrees(traj[0][2]),
             traj[-1][0], traj[-1][1], math.degrees(traj[-1][2])))
    print()

    cases = [
        ("完美对齐", (0.0, 0.0, 0.0)),
        ("横向偏 10cm", (0.10, 0.0, 0.0)),
        ("横向偏 30cm", (0.30, 0.0, 0.0)),
        ("朝向偏 10°", (0.0, 0.0, math.radians(10))),
        ("复合扰动", (0.15, -0.10, math.radians(-8))),
    ]

    print("%-12s %8s %8s %10s %10s %8s" %
          ("场景", "终点误差", "朝向误差", "最大横向偏", "步数", "用时"))
    print("-" * 62)
    ok_all = True
    for name, off in cases:
        (ex, ey, eyaw), steps, path, max_lat = simulate(traj, off)
        err = math.hypot(ex - traj[0][0], ey - traj[0][1])
        yerr = abs(math.degrees(wrap_pi(eyaw - traj[0][2])))
        t = steps * DT
        flag = "" if err < 0.35 else "  <-- 未收敛"
        if err >= 0.35:
            ok_all = False
        print("%-12s %7.2fm %7.1f° %9.2fm %9d %7.1fs%s" %
              (name, err, yerr, max_lat, steps, t, flag))

    print()
    if ok_all:
        print("结论: 控制律符号正确，各种扰动能收敛回起点。")
    else:
        print("结论: 存在不收敛的场景，需要调增益。")
    return 0 if ok_all else 1


if __name__ == '__main__':
    raise SystemExit(main())
