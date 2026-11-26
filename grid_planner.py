#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""grid_planner.py —— 栅格 A* 规划层（只出路径，不出速度）

它夹在哪
--------
    /map + /scan  ->  [本模块]  ->  一串正交路径点  ->  Straight / Shifter

执行器一行都不用改。Straight 的 Stanley 双闭环、Shifter 的 0.7m 分段横移
与中途摆正，都是实车调过的；这里只负责告诉它「往哪走」，不接管怎么走。
把规划和执行分开，好处是规划出问题最坏是「路径不好走」，不会把车开歪。

为什么栅格要跟着车头转
----------------------
执行器只有两种平移：沿车头（Straight）、垂直车头（Shifter）。斜着走做不到
—— PARALLEL 模式下一次只能给一个方向。所以路径必须是**车头系里的正交折线**。

早先的版本在世界系做 A*（上下左右），现场一跑就露馅：车头 -149°，
世界系的 x/y 段投到车头系，两个分量一样大，to_actions 一条都拆不开，
A* 等于白算。所以现在每次规划都开一个**以车头为 x' 轴**的局部窗口，
采样、搜索、输出全在车头系里做，出来的步天然就是「直行一格」或「横移
一格」。

窗口不是全图
------------
现场地图 4000x4000 @0.05m（200m x 200m）。全世界重采样 + 膨胀要 2.7 秒，
规划一次上秒 —— 没法用。改成每次只在起点周围开一个 16m x 16m 的窗口
（0.1m 一格 = 160x160 = 2.56 万格），采样 + 膨胀 + 搜索合计 30~60ms。
单次移动上限本来就是 6m，16m 窗口绰绰有余；目标再远直接不规划，退回
原来的 L 形。

膨胀半径按半车宽
----------------
ranger mini 3.0 宽 0.71m，半宽 0.355m。膨胀小于这个值就等于「认为车能
穿墙」。早先试过一路退到 0.12，结果 0.5m 的缝也被判「能过」，车 0.71m
宽物理上根本挤不进去 —— 规划越顺畅，实车撞得越狠。
所以只留两档：0.42（留 6cm 余量）和 0.34（贴半车宽）。

激光覆盖层
----------
不建持久动态地图。只记「最近 life 秒内被激光命中过的格子」，过期自动失效
—— 障碍搬走以后激光不再打它，2 秒后路就通了。不做射线清除（从车到命中
点沿途标空）：那个每帧要遍历上万格，10Hz 下吃 20% CPU，换来的只是「搬走
的东西立刻消失」，2 秒和 0 秒对现场没区别。

依赖
----
numpy 有就用来加速地图解析和窗口采样（4000x4000 的图，纯 Python 转一遍
要 8 秒），没有就退回纯 Python。功能完全一样，只是慢。
"""

import heapq
import math
import time

try:
    import numpy as _np
except Exception:            # 车上一般是有的，PC 上可能没有
    _np = None

INF = float('inf')

# 4 邻域：(di, dj, 步长)。窗口是车头系，所以这四个方向就是
# 「前 / 后 / 左 / 右」，一个不差地对应 Straight 和 Shifter。
NEIGH4 = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0))

# 拐弯惩罚（单位：格）。0.8 表示「宁可多走 0.8 格也不多拐一次」。
# 太大（>2）会为了不拐弯绕远路；太小（<0.3）压不住碎步。
TURN_PEN = 0.8

# 膨胀半径梯度。下限是半车宽，不是"越小越敢走"。
INFLATE_LADDER = (0.42, 0.34)

# 局部窗口边长（米）。单次移动上限 6m，16m 足够绕开一个大障碍还能走完。
WINDOW = 8.0


# ---------------------------------------------------------------- 地图解析
def _resample_py(data, w0, h0, k):
    """按 k x k 块重采样，块内取 max（有一格是墙就算墙）。纯 Python 版。"""
    if k <= 1:
        out = bytearray(w0 * h0)
        for idx in range(w0 * h0):
            out[idx] = 1 if data[idx] > 50 else 0
        return out, w0, h0
    w = w0 // k
    h = h0 // k
    out = bytearray(w * h)
    for j in range(h):
        row0 = j * k * w0
        for i in range(w):
            hit = 0
            for dj in range(k):
                base = row0 + dj * w0 + i * k
                for di in range(k):
                    if data[base + di] > 50:
                        hit = 1
                        break
                if hit:
                    break
            out[j * w + i] = hit
    return out, w, h


def load_map(msg, res=0.1, unknown_blocked=False):
    """OccupancyGrid -> (flat bytearray, np 数组或 None, w, h, res, ox, oy)。

    unknown（-1）默认**当空**：室外地图大片未知，当占用会直接无解。
    风险由激光层兜底。
    """
    info = msg.info
    src = info.resolution
    w0, h0 = info.width, info.height
    data = msg.data
    if len(data) != w0 * h0:
        raise ValueError('地图数据长度 %d 和 %dx%d 不符' % (len(data), w0, h0))
    k = max(1, int(round(res / src)))

    if _np is not None:
        arr = _np.asarray(data, dtype=_np.int16).reshape(h0, w0)
        if unknown_blocked:
            arr = _np.where(arr < 0, 100, arr)
        occ = arr > 50
        if k > 1:
            h = (h0 // k) * k
            w = (w0 // k) * k
            occ = occ[:h, :w].reshape(h // k, k, w // k, k).max(axis=(1, 3))
            h //= k
            w //= k
        else:
            h, w = h0, w0
        u8 = occ.astype(_np.uint8)
        return (bytearray(u8.tobytes()), u8, w, h, src * k,
                info.origin.position.x, info.origin.position.y)

    if unknown_blocked:
        data = [100 if v < 0 else v for v in data]
    flat, w, h = _resample_py(data, w0, h0, k)
    return flat, None, w, h, src * k, info.origin.position.x, \
        info.origin.position.y


def _dilate_py(m, w, h, r):
    if r <= 0:
        return m
    n = len(m)
    for _ in range(r):
        out = bytearray(m)
        for i in range(w, n):
            if m[i - w]:
                out[i] = 1
        for i in range(0, n - w):
            if m[i + w]:
                out[i] = 1
        for j in range(h):
            b = j * w
            for i in range(b + 1, b + w):
                if m[i - 1]:
                    out[i] = 1
            for i in range(b, b + w - 1):
                if m[i + 1]:
                    out[i] = 1
        m = out
    return m


def _dilate_np(m, r):
    for _ in range(r):
        n = m.copy()
        n[1:, :] |= m[:-1, :]
        n[:-1, :] |= m[1:, :]
        n[:, 1:] |= m[:, :-1]
        n[:, :-1] |= m[:, 1:]
        m = n
    return m


# ---------------------------------------------------------------- 窗口
class Window(object):
    """以 (cx, cy) 为中心、x' 轴指向 yaw 的方形栅格窗口。

    flat[j * n + i] == 1 表示不可走（已经膨胀过）。
    局部坐标 (u, v) 与世界坐标的关系：
        世界 = 中心 + R(yaw) * (u, v)
    """

    def __init__(self, cx, cy, yaw, res, n, flat, inflate=0.0):
        self.cx = cx
        self.cy = cy
        self.yaw = yaw
        self.res = res
        self.n = n
        self.w = n
        self.h = n
        self.half = n * res * 0.5
        self.flat = flat
        self.inflate = inflate
        self.c = math.cos(yaw)
        self.s = math.sin(yaw)

    def ij(self, x, y):
        dx, dy = x - self.cx, y - self.cy
        u = self.c * dx + self.s * dy
        v = -self.s * dx + self.c * dy
        return (int(math.floor((u + self.half) / self.res)),
                int(math.floor((v + self.half) / self.res)))

    def xy(self, i, j):
        u = (i + 0.5) * self.res - self.half
        v = (j + 0.5) * self.res - self.half
        return (self.cx + self.c * u - self.s * v,
                self.cy + self.s * u + self.c * v)

    def inside(self, i, j):
        return 0 <= i < self.n and 0 <= j < self.n

    def blocked(self, i, j):
        if not self.inside(i, j):
            return True
        return bool(self.flat[j * self.n + i])


# ---------------------------------------------------------------- 激光层
class LaserOverlay(object):
    """激光实时占用，按**世界格**存（窗口每次重开，世界格不用重算）。"""

    def __init__(self, gres, gox, goy, gw, gh, radius=3, life=2.0):
        self.res = gres
        self.ox = gox
        self.oy = goy
        self.gw = gw
        self.gh = gh
        self.r = radius
        self.life = life
        self.hits = {}          # (gi, gj) -> 最后命中时间
        self.updates = 0
        self.marked = 0

    def update(self, pose, scan, blind=0.60, max_r=6.0, stride=2):
        """一帧激光打进覆盖层。pose = (x, y, yaw)，map 系。

        scan 的 frame 是 base_link（point_to_scan.launch 里设了
        target_frame=base_link），所以束角直接加 yaw 就是世界方向。

        stride 是抽束间隔。720 束全打、每束写 49 格是 3.5 万次字典写，
        10Hz 下能吃 30% CPU；隔一束取一次，对「那里有没有东西」这个判断
        没有可感知的差别（相邻两束在 6m 处只差 5cm）。
        """
        if scan is None or pose is None:
            return self.marked
        px, py, yaw = pose[0], pose[1], pose[2]
        now = time.time()
        res, ox, oy = self.res, self.ox, self.oy
        R = self.r
        gw, gh = self.gw, self.gh
        amin = scan.angle_min
        ainc = scan.angle_increment
        rng = scan.ranges
        hits = self.hits
        self.marked = 0

        for k in range(0, len(rng), max(1, stride)):
            d = rng[k]
            if d != d or d < blind or d > max_r:
                continue
            a = yaw + amin + k * ainc
            ci = int(math.floor((px + d * math.cos(a) - ox) / res))
            cj = int(math.floor((py + d * math.sin(a) - oy) / res))
            for dj in range(-R, R + 1):
                j = cj + dj
                if j < 0 or j >= gh:
                    continue
                for di in range(-R, R + 1):
                    i = ci + di
                    if 0 <= i < gw:
                        hits[(i, j)] = now
                        self.marked += 1
        self.updates += 1
        return self.marked

    def project(self, win):
        """把有效命中投影到窗口坐标系，返回 set of 窗口索引。

        投影一次比「A* 每一步都做坐标变换」快两个数量级 —— 前者几千次，
        后者几十万次。
        """
        if not self.hits:
            return set()
        now = time.time()
        life = self.life
        res, ox, oy = self.res, self.ox, self.oy
        n = win.n
        out = set()
        for (gi, gj), t in self.hits.items():
            if now - t > life:
                continue
            x = ox + (gi + 0.5) * res
            y = oy + (gj + 0.5) * res
            i, j = win.ij(x, y)
            if 0 <= i < n and 0 <= j < n:
                out.add(j * n + i)
        return out

    def purge(self, force=False):
        """删过期键。不删也不错（project 会过滤），但字典会一直涨。"""
        if not self.hits:
            return 0
        if not force and self.updates % 20:
            return 0
        now = time.time()
        life = self.life
        dead = [k for k, t in self.hits.items() if now - t > life]
        for k in dead:
            del self.hits[k]
        return len(dead)


# ---------------------------------------------------------------- A*
class AStar(object):
    """4 邻域 A*，带方向状态（压锯齿）。窗口是车头系，所以步就是动作。"""

    def __init__(self, win, extra=None, turn_pen=TURN_PEN):
        self.g = win
        self.extra = extra
        self.turn_pen = turn_pen

    def _blocked(self, i, j):
        g = self.g
        if not g.inside(i, j):
            return True
        k = j * g.n + i
        if g.flat[k]:
            return True
        return self.extra is not None and k in self.extra

    def _nearest_free(self, i, j, radius=8):
        if not self._blocked(i, j):
            return (i, j)
        for r in range(1, radius + 1):
            best = None
            bd = None
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    if max(abs(di), abs(dj)) != r:
                        continue
                    if self._blocked(i + di, j + dj):
                        continue
                    d = di * di + dj * dj
                    if bd is None or d < bd:
                        bd, best = d, (i + di, j + dj)
            if best is not None:
                return best
        return None

    def plan(self, sx, sy, gx, gy, timeout=0.6):
        g = self.g
        n = g.n
        si, sj = g.ij(sx, sy)
        gi, gj = g.ij(gx, gy)

        start = self._nearest_free(si, sj)
        if start is None:
            return None
        si, sj = start
        goal = self._nearest_free(gi, gj)
        if goal is None:
            return None
        if goal != (gi, gj):
            # 目标落在障碍/膨胀区里。挪一点点（点位贴墙、膨胀保守）可以，
            # 挪一大截不行 —— 那是点位点错了，该报错让人重点，不是偷偷
            # 跑到别处说"到了"。
            if math.hypot(goal[0] - gi, goal[1] - gj) * g.res > 0.25:
                return None
        gi, gj = goal

        if (si, sj) == (gi, gj):
            return [(sx, sy), (gx, gy)]

        N = n * n
        gsc = [INF] * N
        came = {}
        closed = bytearray(N)
        openq = []

        # 起点直接展开成 4 个带方向的状态。省掉「无方向」这第 5 种状态，
        # 状态空间从 5N 压回 4N。
        for d, (di, dj, c) in enumerate(NEIGH4):
            ni, nj = si + di, sj + dj
            if self._blocked(ni, nj):
                continue
            k = nj * n + ni
            if c < gsc[k]:
                gsc[k] = c
                came[k] = (-1, d)
                heapq.heappush(openq, (c + abs(gi - ni) + abs(gj - nj),
                                       c, k, d))
        if not openq:
            return None

        goal_k = gj * n + gi
        t0 = time.time()
        cnt = 0
        found = None

        while openq:
            f, gc, cur, d = heapq.heappop(openq)
            if closed[cur]:
                continue
            closed[cur] = 1
            if cur == goal_k:
                found = (cur, d)
                break
            cnt += 1
            if not (cnt & 2047) and time.time() - t0 > timeout:
                break
            ci = cur % n
            cj = cur // n
            for nd, (di, dj, step) in enumerate(NEIGH4):
                ni, nj = ci + di, cj + dj
                if not g.inside(ni, nj):
                    continue
                nk = nj * n + ni
                if closed[nk] or self._blocked(ni, nj):
                    continue
                ng = gc + step + (self.turn_pen if nd != d else 0.0)
                if ng < gsc[nk]:
                    gsc[nk] = ng
                    came[nk] = (cur, nd)
                    heapq.heappush(openq, (ng + abs(gi - ni) + abs(gj - nj),
                                           ng, nk, nd))

        if found is None:
            return None

        cells = []
        cur, d = found
        while True:
            cells.append(cur)
            if cur not in came:
                break
            prev, _pd = came[cur]
            if prev < 0:
                break
            cur = prev
        cells.reverse()

        # 顺序很重要：先 simplify 合并共线格点，再 snap 对齐首尾。
        # 反过来的话 snap 只动首尾、中间还留着格中心（差半格），simplify
        # 就认为它们不共线，整条线变成一串微斜段，to_actions 直接判"拆不开"
        # —— 一次全挂，而且从日志完全看不出为什么。
        path = simplify([g.xy(k % n, k // n) for k in cells])
        return snap_ends(path, sx, sy, gx, gy, g.yaw)


# ---------------------------------------------------------------- 后处理
def simplify(path, eps=1e-6):
    """删掉共线的中间点。A* 的逐步格点没必要全喂给执行器。"""
    if path is None or len(path) <= 2:
        return path
    keep = [path[0]]
    for k in range(1, len(path) - 1):
        x0, y0 = keep[-1]
        x1, y1 = path[k]
        x2, y2 = path[k + 1]
        if abs((x1 - x0) * (y2 - y1) - (y1 - y0) * (x2 - x1)) > eps:
            keep.append(path[k])
    keep.append(path[-1])
    return keep


def to_actions(path, yaw, tol=0.02, skew_max=0.35):
    """正交折线 -> [(kind, value), ...]，kind 是 'straight' / 'shift'。

    value 单位 m，straight 正=沿车头前进，shift 正=向左。

    yaw 是车头朝向。窗口是车头系，所以正常路径投过来只有一个分量；但车头
    和窗口之间只要有一点差（规划之后又转了几度），另一个分量就不为零 ——
    这里必须**拆**成两段，不能丢。

    踩过的坑：早先写的是「另一个分量小于 0.25*val 就当它不存在」，结果车头
    歪 10° 时每 2m 丢掉 0.35m 的横向量，终点直接差 36cm，日志却一切正常
    （动作只有一个"直行 1.87m"）。所以要么拆，要么拒绝，绝不丢。

    skew_max：横向分量相对主分量的比例上限。超过就认为「车头太斜，横移量
    比直行还夸张，不如退回 L 形」，返回 None。tan14°≈0.25、tan19°≈0.35。
    """
    if not path or len(path) < 2:
        return []
    c, s = math.cos(yaw), math.sin(yaw)
    acts = []
    for k in range(1, len(path)):
        x0, y0 = path[k - 1]
        x1, y1 = path[k]
        dx, dy = x1 - x0, y1 - y0
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            continue
        u = c * dx + s * dy
        v = -s * dx + c * dy
        mag = max(abs(u), abs(v))
        if mag < 1e-9:
            continue
        if abs(u) >= abs(v):
            kind, val, other = 'straight', u, v
        else:
            kind, val, other = 'shift', v, u

        if abs(other) <= tol:
            acts.append([kind, val])
            continue
        if abs(other) > skew_max * mag:
            return None
        # 斜段：拆成「沿车头走 + 垂直横移」。几何上完全等价，执行器也做得到
        # —— 只是慢（PARALLEL 只有 0.16m/s）。
        acts.append(['straight', u])
        acts.append(['shift', v])

    merged = []
    for kind, val in acts:
        if merged and merged[-1][0] == kind:
            merged[-1][1] += val
        else:
            merged.append([kind, val])
    return [(k, v) for k, v in merged if abs(v) > 1e-3]


def snap_ends(path, sx, sy, gx, gy, yaw):
    """把首末段沿主轴拉到真实起终点。

    路径点是格中心，直接用会累积半格误差：空场 4m 直行会走成 3.9m、终点
    差 10cm —— 日志一切正常，只有落点偏。首末段本来就是纯轴方向，把长度
    拉一下就能对齐。

    拉的是「整段所在的那条轴」：首段沿 x' 时把 p[0]、p[1] 的 v 一起对齐到
    起点，末段沿 v 时把 p[-2]、p[-1] 的 u 一起对齐到目标。只改一个点会把
    那段掰成斜的。相邻同向段已经被 simplify 合并了，所以改一个点的坐标
    不会让上一段变斜。
    """
    if not path or len(path) < 2:
        return path
    c, s = math.cos(yaw), math.sin(yaw)

    def loc(p):
        dx, dy = p[0] - sx, p[1] - sy
        return (c * dx + s * dy, -s * dx + c * dy)

    def wld(u, v):
        return (sx + c * u - s * v, sy + s * u + c * v)

    q = list(path)
    u0, v0 = loc(q[0])
    u1, v1 = loc(q[1])
    if abs(v1 - v0) < 1e-9:                       # 首段沿 u
        q[0] = (sx, sy)
        q[1] = wld(u1, 0.0)
    elif abs(u1 - u0) < 1e-9:                     # 首段沿 v
        q[0] = (sx, sy)
        q[1] = wld(0.0, v1)

    un, vn = loc(q[-1])
    um, vm = loc(q[-2])
    ug, vg = loc((gx, gy))
    if abs(vn - vm) < 1e-9:                       # 末段沿 u
        q[-1] = (gx, gy)
        q[-2] = wld(um, vg)
    elif abs(un - um) < 1e-9:                     # 末段沿 v
        q[-1] = (gx, gy)
        q[-2] = wld(ug, vm)
    return q


# ---------------------------------------------------------------- 门面
class Planner(object):
    """静态图 + 激光层 + 旋转窗口 A* 的对外接口。"""

    def __init__(self, res=0.1, life=2.0, laser_r=3, window=WINDOW,
                 unknown_blocked=False):
        self.res = res
        self.life = life
        self.laser_r = laser_r
        self.window = window
        self.unknown_blocked = unknown_blocked
        self.flat = None
        self.np_flat = None
        self.w = self.h = 0
        self.ox = self.oy = 0.0
        self.overlay = None
        self.inflate = None
        self.last_ms = 0.0
        self.last_win_ms = 0.0
        self.last_len = 0.0

    def load(self, msg):
        (self.flat, self.np_flat, self.w, self.h,
         self.res, self.ox, self.oy) = load_map(
            msg, self.res, self.unknown_blocked)
        self.overlay = LaserOverlay(self.res, self.ox, self.oy, self.w, self.h,
                                    radius=self.laser_r, life=self.life)
        return True

    # -------------------------------------------------------- 窗口
    def _build(self, cx, cy, yaw, inflate, half=None):
        """造一个以 (cx, cy) 为中心、x' 沿 yaw 的窗口。"""
        if half is None:
            half = self.window
        n = max(8, int(round(2.0 * half / self.res)))
        half = n * self.res * 0.5
        c, s = math.cos(yaw), math.sin(yaw)
        r = int(round(inflate / self.res))

        if _np is not None and self.np_flat is not None:
            idx = (_np.arange(n) + 0.5) * self.res - half
            uu, vv = _np.meshgrid(idx, idx)          # uu, vv 都是 n x n
            wx = cx + c * uu - s * vv
            wy = cy + s * uu + c * vv
            gi = _np.floor((wx - self.ox) / self.res).astype(_np.int32)
            gj = _np.floor((wy - self.oy) / self.res).astype(_np.int32)
            ok = (gi >= 0) & (gi < self.w) & (gj >= 0) & (gj < self.h)
            m = _np.ones((n, n), _np.uint8)
            # np_flat 其实是 2D（h x w），用二维 fancy index 取，别自己算扁平下标
            # —— 按扁平算就得再乘一次 w，而 w 在原代码里被 numpy 分支漏除过。
            m[ok] = self.np_flat[gj[ok], gi[ok]]
            if r > 0:
                m = _dilate_np(m, r)
            flat = bytearray(m.tobytes())
        else:
            flat = bytearray(n * n)
            for j in range(n):
                v = (j + 0.5) * self.res - half
                for i in range(n):
                    u = (i + 0.5) * self.res - half
                    x = cx + c * u - s * v
                    y = cy + s * u + c * v
                    gi = int(math.floor((x - self.ox) / self.res))
                    gj = int(math.floor((y - self.oy) / self.res))
                    if 0 <= gi < self.w and 0 <= gj < self.h:
                        flat[j * n + i] = self.flat[gj * self.w + gi]
                    else:
                        flat[j * n + i] = 1
            if r > 0:
                flat = _dilate_py(flat, n, n, r)

        return Window(cx, cy, yaw, self.res, n, flat, inflate=inflate)

    # -------------------------------------------------------- 规划
    def plan(self, sx, sy, gx, gy, yaw, timeout=0.6):
        """返回 (path, inflate_used) 或 (None, None)。path 是世界坐标折线。"""
        if self.flat is None:
            return (None, None)
        d = math.hypot(gx - sx, gy - sy)
        if d > 2 * self.window:
            # 太远了。硬要规划就得开一个巨大的窗口（上秒级），不如让调用方
            # 退回 L 形 —— 那条路虽然不绕障，但至少不卡住。
            return (None, None)

        # 窗口**以起点和目标的中点为心**，不是以起点为心。
        # 早先以起点为心、半宽 8m，结果 8m 的目标正好落在窗口边界上：
        # 边界格一律当障碍，目标被 _nearest_free 往里挪，A* 就开始画大圈
        # —— 8m 直路算出来 27m、还带倒车。这个坑很隐蔽，因为短距离完全正常。
        half = max(self.window, d * 0.5 + 3.0)

        # 每一档膨胀都跑一遍，按「路径长度 + 膨胀代价」挑最优，而不是
        # 「第一档能通就用」。
        #
        # 为什么必须这样：实车点 1 是一条 1.53m 的直线，0.42 膨胀下差一点点
        # 不通、但绕行通，于是它老老实实绕了 7.60m。而 0.34 膨胀下直线直接
        # 通。现场看到的就是"明明直着能到，它非要绕一大圈"。
        #
        # 评分里 1cm 膨胀 ≈ 3cm 路程：宁可多走 3cm 也要多留 1cm 余量。
        best = None
        t0 = time.time()
        for inf in INFLATE_LADDER:
            tw = time.time()
            win = self._build((sx + gx) * 0.5, (sy + gy) * 0.5, yaw, inf, half)
            extra = self.overlay.project(win) if self.overlay else None
            self.last_win_ms = (time.time() - tw) * 1000.0
            path = AStar(win, extra).plan(sx, sy, gx, gy, timeout=timeout)
            if not path:
                continue
            acts = to_actions(simplify(path), yaw)
            if acts is None:
                continue
            length = sum(abs(v) for _, v in acts)
            score = length + (INFLATE_LADDER[0] - inf) * 3.0
            if best is None or score < best[0]:
                best = (score, path, inf, length)
            if time.time() - t0 > timeout * 2.5:
                break

        self.last_ms = (time.time() - t0) * 1000.0
        if best is None:
            return (None, None)
        self.inflate = best[2]
        self.last_len = best[3]
        return (best[1], best[2])

    def update_scan(self, pose, scan, blind=0.60, max_r=6.0, stride=2):
        if self.overlay is None:
            return 0
        n = self.overlay.update(pose, scan, blind=blind, max_r=max_r,
                                stride=stride)
        self.overlay.purge()
        return n

    def cell(self, x, y):
        """全局图上的占用值（世界对齐，不旋转）。给"目标点是不是墙"用。"""
        if self.flat is None:
            return None
        i = int(math.floor((x - self.ox) / self.res))
        j = int(math.floor((y - self.oy) / self.res))
        if 0 <= i < self.w and 0 <= j < self.h:
            return self.flat[j * self.w + i]
        return None
