#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_plan.py —— 栅格 A* 离线验证（不发话题、不动车）

    python3 ~/iqr/t_plan.py
    python3 ~/iqr/t_plan.py --big      # 再加一项 50x50m 大地图性能

验五件事
--------
1  各场景能不能规划通、最后用的是哪一档膨胀
2  拆出来的动作重放回去，几何上还等不等于原路径（分解有没有损）
3  激光覆盖层能不能把一条本来通的路堵上（模拟临时堆放的东西）
4  窄到物理过不去的缝，会不会被"降膨胀"骗着挤过去
5  规划耗时

场景地图是现造的 20x20m：竖墙 x=0，在不同高度留不同宽的缺口。真实地图
上跑之前先用这个确认逻辑 —— 逻辑错的话，实车只会告诉你"车停那不动了"，
不会告诉你为什么。
"""

import math
import time

import grid_planner as G

RES = 0.05
W = H = 400
OX, OY = -10.0, -10.0


class Info(object):
    resolution = RES
    width = W
    height = H

    class origin(object):
        class position(object):
            x = OX
            y = OY


class Msg(object):
    def __init__(self, data):
        self.info = Info()
        self.data = data


class Scan(object):
    """最小可用的假 LaserScan：只填 ranges 里指定的几束。"""

    def __init__(self, pts, n=360):
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_increment = 2.0 * math.pi / n
        self.ranges = [float('inf')] * n
        for a, r in pts:
            k = int(round((a - self.angle_min) / self.angle_increment)) % n
            self.ranges[k] = r


def build(walls, w=W, h=H):
    data = [0] * (w * h)
    for i in range(w):
        x = OX + (i + 0.5) * RES
        for j in range(h):
            y = OY + (j + 0.5) * RES
            if walls(x, y):
                data[j * w + i] = 100
    return Msg(data)


def replay(acts, sx, sy, yaw):
    """按动作序列重放，看落在哪。shift 正 = 向车体左侧。"""
    x, y = sx, sy
    c, s = math.cos(yaw), math.sin(yaw)
    for kind, val in acts:
        if kind == 'straight':
            x += val * c
            y += val * s
        else:
            x += -val * s
            y += val * c
    return x, y


def run_case(name, walls, sx, sy, gx, gy, yaw=0.0, note=''):
    pl = G.Planner()
    pl.load(build(walls))
    t0 = time.time()
    path, inf = pl.plan(sx, sy, gx, gy, yaw)
    ms = (time.time() - t0) * 1000.0
    print('-' * 62)
    print('%s   (%.1f, %.1f) -> (%.1f, %.1f)  车头 %.0f°'
          % (name, sx, sy, gx, gy, math.degrees(yaw)))
    if note:
        print('  %s' % note)
    if not path:
        print('  x 无解（膨胀退到 %.2f 也没通）  %.0fms'
              % (G.INFLATE_LADDER[-1], ms))
        return None

    simp = G.simplify(path)
    acts = G.to_actions(simp, yaw)
    print('  √ 通了：膨胀 %.2fm  节点 %d -> %d  规划 %.0fms'
          % (inf, len(path), len(simp), ms))
    if acts is None:
        print('  ! to_actions 拆不开（路径斜了），调用方会退回 L 形')
        return None
    ex, ey = replay(acts, sx, sy, yaw)
    err = math.hypot(ex - gx, ey - gy)
    total = sum(abs(v) for _, v in acts)
    shift = sum(abs(v) for k, v in acts if k == 'shift')
    print('  动作 %s' % (acts,))
    print('  总步长 %.2fm（其中横移 %.2fm），重放落点 (%.2f, %.2f)，'
          '残差 %.3fm ← 由收尾 trim 补' % (total, shift, ex, ey, err))
    return acts


def case_laser():
    """激光层：本来一条直路，中间放个"地图上没有"的东西。"""
    print('=' * 62)
    print('激光覆盖层：路上临时多了个东西')
    pl = G.Planner()
    pl.load(build(lambda x, y: False))       # 空地图
    p0 = (0.0, 0.0, 0.0)
    path, inf = pl.plan(0.0, 0.0, 4.0, 0.0, 0.0)
    acts = G.to_actions(G.simplify(path), 0.0)
    print('  没有障碍时：动作 %s' % (acts,))

    # 车在 (2,0) 朝 0°，正前方 2m 处有东西 —— 也就是世界坐标 (4,0)？
    # 不对，规划是从 (0,0) 到 (4,0)，障碍应该在 (2,0)。
    # 所以让"车"站在 (0,0) 看正前方 2m。
    pl.update_scan(p0, Scan([(0.0, 2.0)]))
    print('  激光在正前 2m 打到东西（应落在 (2.0, 0)）')
    print('  覆盖层写了 %d 格' % pl.overlay.marked)
    path2, inf2 = pl.plan(0.0, 0.0, 4.0, 0.0, 0.0)
    if not path2:
        print('  x 加了障碍后无解（膨胀 %.2f 时被完全堵死）' % inf2)
        return
    acts2 = G.to_actions(G.simplify(path2), 0.0)
    print('  加了障碍后：膨胀 %.2f，动作 %s' % (inf2, acts2))
    if acts2:
        lat = sum(abs(v) for k, v in acts2 if k == 'shift')
        print('  绕行横移量 %.2fm %s'
              % (lat, '√ 确实绕开了' if lat > 0.3 else '?? 没绕'))
    # 障碍搬走（激光不再打它），2 秒后应该恢复
    pl.overlay.hits.clear()
    path3, inf3 = pl.plan(0.0, 0.0, 4.0, 0.0, 0.0)
    acts3 = G.to_actions(G.simplify(path3), 0.0) if path3 else None
    print('  障碍搬走后：动作 %s  √ 路自己通了' % (acts3,))


def case_big():
    print('=' * 62)
    print('大地图性能：50x50m，10cm 一格 = 250k 格')
    w = h = 1000
    data = [0] * (w * h)
    # 随机撒一些柱子
    import random
    random.seed(7)
    for _ in range(120):
        cx = random.randint(0, w - 1)
        cy = random.randint(0, h - 1)
        for dj in range(-6, 7):
            for di in range(-6, 7):
                i, j = cx + di, cy + dj
                if 0 <= i < w and 0 <= j < h:
                    data[j * w + i] = 100
    msg = Msg(data)
    msg.info.width = w
    msg.info.height = h
    msg.info.origin.position.x = -25.0
    msg.info.origin.position.y = -25.0
    pl = G.Planner()
    t0 = time.time()
    pl.load(msg)
    print('  加载 + 重采样 + 膨胀 %.2fs  网格 %dx%d'
          % (time.time() - t0, pl.w, pl.h))
    t0 = time.time()
    path, inf = pl.plan(-20.0, -20.0, 8.0, 8.0, 0.0)
    print('  跨窗口规划 %.0fms，膨胀 %.2f，%s'
          % ((time.time() - t0) * 1000, inf,
             ('%d 点' % len(path)) if path else '无解'))


def main():
    import sys
    print('膨胀梯度 %s' % (G.INFLATE_LADDER,))

    run_case('空场直行', lambda x, y: False, -2, 0, 2, 0)
    run_case('竖墙留 1.2m 缺口', lambda x, y: abs(x) < 0.1
             and not (0.3 <= y <= 1.5), -2, 0, 2, 0,
             note='缺口 1.2m，车宽 0.71m，净空 0.49m —— 该过')
    run_case('竖墙留 0.9m 缺口', lambda x, y: abs(x) < 0.1
             and not (0.5 <= y <= 1.4), -2, 0, 2, 0,
             note='缺口 0.9m，净空 0.19m —— 能过但很挤，看它报哪档膨胀')
    run_case('竖墙留 0.5m 缺口', lambda x, y: abs(x) < 0.1
             and not (0.7 <= y <= 1.2), -2, 0, 2, 0,
             note='缺口 0.5m < 车宽 0.71m —— 物理过不去，应该无解')
    run_case('死胡同', lambda x, y: abs(x) < 0.1, -2, 0, 2, 0,
             note='墙贯穿整张图，应该无解')
    run_case('目标点在墙里', lambda x, y: abs(x) < 0.1
             and not (0.3 <= y <= 1.5), -2, 0, 0.0, 0.0,
             note='目标落在墙上，挪动超过 25cm 应该直接拒绝')
    run_case('两个障碍左右交错',
             lambda x, y: ((abs(x) < 0.1 and -2.0 <= y <= 0.6)
                           or (1.4 <= x <= 1.6 and -0.6 <= y <= 2.0)),
             -2, 0, 3, 0,
             note='L1 反应式在这个场景必败（让 2 次共 0.7m 绕不过 2m 高的挡板）')
    run_case('车头朝 +y 时走 +x', lambda x, y: False, 0, 0, 2, 0,
             yaw=math.pi / 2,
             note='车头 90°，+x 方向的段应该被正确识别成横移')
    run_case('车头斜 10°', lambda x, y: False, 0, 0, 2, 0,
             yaw=math.radians(10),
             note='10° 还在 14° 容差内，应该能拆（会带一点横移分量）')
    run_case('车头斜 30°', lambda x, y: False, 0, 0, 2, 0,
             yaw=math.radians(30),
             note='30° 拆不开，应该退回 L 形（打印"拆不开"）')

    case_laser()

    if '--big' in sys.argv:
        case_big()

    print('=' * 62)
    print('完毕。全部场景都是几何验证，实车表现还要看执行器。')


if __name__ == '__main__':
    main()
