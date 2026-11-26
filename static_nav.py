#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""static_nav.py —— 静态导航：只靠"静态地图 + 定位 + 激光"，不用 move_base

【为什么不走 move_base】
  move_base 那一套（代价地图 + 全局/局部规划 + DWA + rviz）是为"未知或
  动态环境、有障碍要绕"准备的。我们的活是：在一条已知通道里，往前走、
  换个车道（横移）。用不上规划器，反而多三样麻烦：代价地图 tf 超时、
  膨胀层把窄通道堵死、规划器时不时重规划导致车一顿一顿。
  这里直接把目标点拆成两个基本动作，用已验证过的控制律执行：

      目标点 = 沿轴向走 u  +  侧向平移 v
      u 用 mission.Straight  （map 反馈，横向+航向双闭环，颠簸会自己扳回来）
      v 用 mission.Shifter   （四轮四转 PARALLEL，舵角 ~89°）

  轴向 ax 怎么取（这条决定了"看起来正不正"）：
    车头与「车头→目标」的夹角 ≤ ALIGN_DEG(8°) 时，ax 直接取那个方向
    —— 车真的沿 A→B 那条线走。以前固定取"当前车头"，于是走的是
    "先沿车头直行、再横移"的 L 形；车头与目标差 5° 时，这条 L 形
    离直线最远能到 16cm，前端画的是直线，看着就是"沿着线走有点小歪"。
    夹角更大时才退回 L 形（换个车道那种 90° 横移就属于这种）。

  所以"直线前进"和"横移"这两个需求是**基本动作**，任意目标点都是它俩的
  组合 —— 不需要旋转、不需要掉头、不需要绕障。

【和 move_base 的关系】
  完全不依赖。需要的东西只有三样：
    /map            静态地图（map_server 发的，latch）
    map->base_link  scan_loc.py 定位出来的位姿
    /scan_filtered  激光，用来量行进方向净距（保险）
  起法见 static_bringup.launch / ros_2_static.sh：只有 map_server + 底盘。

【会做哪些检查（不动车之前）】
  1. 单次移动距离上限 --max（默认 6m），防止手滑点太远
  2. 目标格是不是障碍（静态地图 >50 判占用）→ 直接拒绝
  3. 两段折线（先直行后横移）有没有穿过障碍 → 拒绝
  4. 车头与轴向差 >10° → Straight 会拒绝起步，先摆正车
  5. 行进方向激光净距 < 0.75m → 停车（Straight/Shifter 内部自带）

【用法】
  # 只看计划，不动车（安全，先跑这个）
  python3 ~/iqr/static_nav.py --dry -p 1.20,0.40

  # 真走
  python3 ~/iqr/static_nav.py -p 1.20,0.40
  # 走一串点（依次到点）
  python3 ~/iqr/static_nav.py -p 1.20,0.40 -p 1.20,1.05
  # 按已有任务文件里的落点走（mission_loop1.json 的每段 stop）
  python3 ~/iqr/static_nav.py -m loop1 --dry
  # 先横移再直行（默认是先直行再横移，和往返换道一致）
  python3 ~/iqr/static_nav.py -p 0.0,1.0 --shift-first
  # 关掉地图合法性检查（调试用，别常用）
  python3 ~/iqr/static_nav.py -p 1.2,0.4 --no-map-check

  ⚠ 网页上的「直达」按钮走的就是这里：点一下地图 → 车直线+横移过去。
"""

import argparse
import math
import re
import sys

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid

import mission as M

try:
    import grid_planner as G
except Exception:            # 缺文件时不让整个静态导航起不来
    G = None

TOL_DEFAULT = 0.03       # 到点容差（m），小于这个不再修
COMP_TOL = 0.03          # 分量小于 3cm 就忽略，免得抖
MAX_DIST_DEFAULT = 6.0   # 单次移动上限（m）
ALIGN_DEG = 8.0          # 车头与"车头→目标"夹在此内，就直接沿目标方向走直线
# 收尾微补的两条线：横向残留靠一次短横移吃掉（比再来一遍直行干净），
# 纵向残留靠直行。低于阈值不动 —— 2cm 的横移光"到位容差"就 3cm，
# 走了也是白走。
TRIM_U_MIN = 0.020
TRIM_V_MIN = 0.012


class StaticNav(object):

    def __init__(self, dry=False, max_dist=MAX_DIST_DEFAULT, shift_first=False,
                 tol=TOL_DEFAULT, use_map=True, fix=True,
                 avoid=True, side_step=0.35, side_need=0.90, side_budget=1.0,
                 tries=2, plan=True):
        self.dry = dry
        self.max_dist = max_dist
        self.shift_first = shift_first
        self.tol = tol
        self.use_map = use_map
        self.fix = fix
        # 注意别叫 self.plan —— 类里已经有 plan() 方法，同名会把方法覆盖成
        # 一个 bool，dry 一跑就是 "'bool' object is not callable"。
        self.use_plan = plan          # 用栅格 A* 规划（失败自动退回 L 形）

        # L1 反应式让障：直行被挡 -> 左右比净距 -> 横移一小步 -> 接着走
        self.avoid = avoid
        self.side_step = side_step      # 单次让开多少（m）
        self.side_need = side_need      # 该侧至少要多空才敢让（m）
        self.side_budget = side_budget  # 一段内累计让开上限（m）
        self.tries = tries              # 一段内最多让几次
        self.walker = None              # setup 里建，让障逻辑都在 mission.LineWalker

        self.rot = None
        self.straight = None
        self.shift = None
        self.map_src = None

        self.res = None
        self.ox = self.oy = None
        self.mw = self.mh = 0
        self.grid = None
        self.have_map = False
        self.map_msg = None
        self.planner = None

    # ------------------------------------------------------------ 准备
    def setup(self):
        """建控制器 + 等 tf + 取地图。返回 False 表示环境不全，别动车。"""
        if not self.dry:
            self.rot = M.Rotator()
            self.straight = M.Straight()
            self.shift = M.Shifter()
        self.map_src = M.PoseSource('map')
        # 横移中途修正要用到 straight（前后挪）和 rot（摆正），map_src 也得给
        # 它 —— 侧移时 odom 的 yaw 不可信，光靠 odom 会时好时坏。
        if self.shift is not None:
            self.shift.map_src = self.map_src
            self.shift.straight = self.straight
            self.shift.rot = self.rot
        if self.straight is not None:
            # 起步车头歪 >6° 时，Straight.along() 会用这个 rot 先摆正
            self.straight.rot = self.rot
            self.walker = M.LineWalker(
                self.straight, self.shift, self.map_src,
                avoid=self.avoid, side_step=self.side_step,
                side_need=self.side_need, side_budget=self.side_budget,
                tries=self.tries)

        rospy.loginfo("静态导航：等 map -> base_link ...")
        p = self.map_src.wait(15.0)
        if p is None:
            rospy.logerr("拿不到 map -> base_link，静态导航起不来。查两样：")
            rospy.logerr("  1) map_server 在不在（没有 /map 就没有地图）")
            rospy.logerr("  2) scan_loc 在不在（map->odom 是它发的）")
            return False
        rospy.loginfo("  位姿就绪：(%.2f, %.2f) %.0f°", p[0], p[1],
                      math.degrees(p[2]))

        if self.use_map and not self._load_map():
            rospy.logwarn("  没地图就只做距离检查，不做障碍检查")
        if self.use_plan:
            self._setup_planner()
        return True

    def _setup_planner(self):
        """建栅格 A* 层。起不来只是失去"绕地图上的障碍"这个能力，
        原来的 L 形 + 反应式让障还在，不该因此拒绝出车。"""
        if G is None:
            rospy.logwarn("  没有 grid_planner.py，走 L 形 + 反应式让障")
            return
        if self.map_msg is None:
            rospy.logwarn("  没拿到 /map，栅格规划用不了，走 L 形")
            return
        try:
            self.planner = G.Planner(res=0.1, life=2.0)
            self.planner.load(self.map_msg)
            rospy.loginfo("  规划层：全局图 %dx%d @%.2fm，规划窗口 %.0fx%.0fm",
                          self.planner.w, self.planner.h, self.planner.res,
                          self.planner.window * 2, self.planner.window * 2)
        except Exception as e:
            rospy.logwarn("  规划层建不起来（%s），走 L 形", e)
            self.planner = None

    def _load_map(self, timeout=6.0):
        try:
            msg = rospy.wait_for_message('/map', OccupancyGrid, timeout=timeout)
        except Exception as e:
            rospy.logwarn("拿不到 /map：%s", e)
            return False
        info = msg.info
        self.res = info.resolution
        self.ox = info.origin.position.x
        self.oy = info.origin.position.y
        self.mw, self.mh = info.width, info.height
        self.grid = np.array(msg.data, dtype=np.int16).reshape(self.mh, self.mw)
        self.have_map = True
        self.map_msg = msg
        rospy.loginfo("  地图 %dx%d @%.3fm，原点 (%.1f, %.1f)",
                      self.mw, self.mh, self.res, self.ox, self.oy)
        return True

    # ------------------------------------------------------------ 地图查询
    def cell(self, x, y):
        """世界坐标 -> 栅格值；出界返回 None。"""
        if self.res is None:
            return None
        i = int(math.floor((x - self.ox) / self.res))
        j = int(math.floor((y - self.oy) / self.res))
        if 0 <= i < self.mw and 0 <= j < self.mh:
            return int(self.grid[j, i])
        return None

    def seg_state(self, x0, y0, x1, y1):
        """线段扫一遍格子：'hit' 撞障碍 / 'out' 出图 / 'unk' 过未知 / None 干净。"""
        if not self.have_map:
            return None
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / max(self.res * 0.5, 0.02)))
        out = None
        for k in range(1, n + 1):
            t = float(k) / n
            v = self.cell(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
            if v is None:
                return 'out'
            if v > 50:
                return 'hit'
            if v < 0:
                out = 'unk'
        return out

    # ------------------------------------------------------------ 计划
    def decompose(self, pose, tx, ty):
        """把目标点拆成 沿轴 u / 侧向 v，并给出轴向 ax。

        轴向优先取「车头 → 目标」的方向：这样车是**真的沿 A→B 那条线**走，
        而不是先沿车头走一段再横移。前端画的是直线，走的却是 L 形，
        两者差一个车头夹角时，看起来就是"沿着线走有点小歪"。

        只有当车头偏离这个方向超过 ALIGN_DEG 时才退回"沿车头走 L 形"：
        Straight 只接 10° 以内的偏差，再大得先转车头，不是它该干的活。
        """
        dx, dy = tx - pose[0], ty - pose[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return 0.0, 0.0, 0.0, pose[2]
        bear = math.atan2(dy, dx)
        if abs(M.wrap_pi(bear - pose[2])) <= math.radians(ALIGN_DEG):
            return d, 0.0, d, bear
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return c * dx + s * dy, -s * dx + c * dy, d, pose[2]

    def plan(self, pts):
        """只算不动。返回每段的文字计划，给网页/--dry 用。"""
        out = []
        p = self.map_src.get(1.0) if self.map_src is not None else None
        if p is None:
            raise RuntimeError('拿不到 map 位姿')
        cur = (p[0], p[1], p[2])
        for n, (tx, ty) in enumerate(pts, 1):
            u, v, d, ax = self.decompose(cur, tx, ty)
            item = {'i': n, 'to': [tx, ty], 'u': u, 'v': v, 'dist': d,
                    'ax': ax}
            if d > self.max_dist:
                item['bad'] = '超过单次上限 %.1fm' % self.max_dist
            elif self.have_map:
                # 先直行到 (x+u*cos(ax), y+u*sin(ax))，再横移到目标
                c, s = math.cos(ax), math.sin(ax)
                mx, my = cur[0] + c * u, cur[1] + s * u
                a = self.seg_state(cur[0], cur[1], mx, my)
                b = self.seg_state(mx, my, tx, ty)
                if self.cell(tx, ty) is not None and (self.cell(tx, ty) or 0) > 50:
                    item['bad'] = '目标点在障碍里'
                elif 'hit' in (a, b):
                    item['bad'] = '路径穿过静态障碍'
                elif 'out' in (a, b):
                    item['bad'] = '路径出地图'
                elif 'unk' in (a, b):
                    item['warn'] = '路径经过未知区'
            out.append(item)

            # 顺便把 A* 会怎么走也算出来，--dry 时不动车就能看它绕不绕。
            # 这是"看一眼"用的：真跑的时候 _leg_plan 会重新规划（激光可能
            # 已经变了），这里算的只是"按当前静态图它打算怎么走"。
            if self.planner is not None and 'bad' not in item:
                if d <= self.planner.window * 2:
                    try:
                        path, inf = self.planner.plan(cur[0], cur[1], tx, ty,
                                                      cur[2])
                    except Exception as e:
                        path, inf = None, None
                        item['plan_err'] = str(e)
                    if path:
                        acts = G.to_actions(G.simplify(path), cur[2])
                        if acts is not None:
                            item['plan'] = (len(acts),
                                            sum(abs(x) for _, x in acts), inf)
                else:
                    item['plan_far'] = True

            cur = (tx, ty, cur[2])
        return out

    # ------------------------------------------------------------ L1 让障
    # 实现在 mission.LineWalker：Runner 的直行腿用的是同一个类。两边各写
    # 一份的话，改了一边忘另一边，就是"网页能绕障、命令行不能绕"。
    def _to_along(self, u_total, ax, tag=''):
        return self.walker.to_along(u_total, ax, tag)

    def _sidestep(self, fwd, tag=''):
        return self.walker.sidestep(fwd, tag)

    # ------------------------------------------------------------ 执行
    def _leg(self, tx, ty, tag='', allow_fix=True):
        p = self.map_src.get(1.0)
        if p is None:
            rospy.logerr("%s 拿不到 map 位姿，中止", tag)
            return False

        u, v, d, ax = self.decompose(p, tx, ty)
        if d > self.max_dist:
            rospy.logerr("%s 目标 %.2fm 超过单次上限 %.1fm，拒绝执行",
                         tag, d, self.max_dist)
            return False
        if d < self.tol:
            rospy.loginfo("%s 已在目标附近（差 %.2fm），跳过", tag, d)
            return True
        if abs(u) < COMP_TOL:
            u = 0.0
        if abs(v) < COMP_TOL:
            v = 0.0

        rospy.loginfo("%s 目标 (%.2f, %.2f)，距离 %.2fm", tag, tx, ty, d)
        rospy.loginfo("    轴向 %.0f°（车头 %.0f°）：沿轴 %+.2fm，侧向 %+.2fm",
                      math.degrees(ax), math.degrees(p[2]), u, v)

        # 静态地图合法性（先直行后横移的那个 L 形折线）
        if self.have_map:
            c, s = math.cos(ax), math.sin(ax)
            mx, my = p[0] + c * u, p[1] + s * u
            a = self.seg_state(p[0], p[1], mx, my)
            b = self.seg_state(mx, my, tx, ty)
            tv = self.cell(tx, ty)
            if tv is not None and tv > 50:
                rospy.logerr("    目标点在障碍里（栅格 %d），拒绝", tv)
                return False
            if 'hit' in (a, b):
                rospy.logerr("    路径穿过静态障碍，拒绝执行（--no-map-check 可绕过）")
                return False
            if 'out' in (a, b):
                rospy.logerr("    路径出地图，拒绝执行")
                return False
            if 'unk' in (a, b):
                rospy.logwarn("    路径经过未知区，激光保险仍生效，谨慎")

        if self.walker is not None:
            self.walker.reset()

        # 先试栅格 A*。它能绕开地图上真有的东西；L 形只会走「先直行再横移」
        # 那一条折线，撞上了只能拒绝执行。A* 规划不了就照旧走 L 形 ——
        # 不是"用 A* 替换 L 形"，是"A* 优先，L 形兜底"。
        if self.use_plan and self.planner is not None and not self.dry:
            r = self._leg_plan(tx, ty, tag)
            if r is not None:
                if not r:
                    return False
                if self.fix and allow_fix:
                    self._trim(tx, ty, ax, tag)
                end = self.map_src.get(0.5)
                if end is not None:
                    rospy.loginfo("    落点 (%.2f, %.2f)，残差 %.3fm",
                                  end[0], end[1],
                                  math.hypot(tx - end[0], ty - end[1]))
                return True

        # 起步前把车头对准轴向。用 bear 当轴向时车头本来就可能差几度，
        # 直接开跑就是"斜着起步再扳回来"—— 看起来就是线起点那段歪的。
        # 摆一下（几度、0.2s）比事后纠偏划算得多。
        if not self.dry:
            self._square(ax, '起步前')
        seq = [('v', v), ('u', u)] if self.shift_first else [('u', u), ('v', v)]
        names = {'u': '直行/后退', 'v': '横移'}

        for kind, val in seq:
            if abs(val) < COMP_TOL:
                continue
            if M.STOP.is_set():
                rospy.logwarn("    收到急停，中止")
                return False
            rospy.loginfo("    -> %s %+.2fm", names[kind], val)
            if self.dry:
                continue
            if kind == 'u':
                if not self._to_along(val, ax, tag):
                    rospy.logerr("    %s失败", names[kind])
                    return False
            else:
                # 横移前把车头拨回轴向：PARALLEL 模式下发不了角速度，
                # 车头歪多少就得歪多少地平移完。虽然 mission.Shifter 内部
                # 会用当前车头做补偿（位置仍然准），但车头会一直歪着，
                # 后面所有动作都别扭，所以还是先摆正（1.2° 以内算了）。
                self._square(ax, '横移前')
                if not self.shift.run(0.0, val):
                    rospy.logerr("    %s未到位", names[kind])
                    return False
                # 横移走完再摆回来：横移本身没法保证车头不动（打滑、
                # 四轮同向的微小不同步），歪着交差的话下一段就沿歪的
                # 车头系分解，越走越斜。
                self._square(ax, '横移后')

        if self.dry:
            rospy.loginfo("    [dry] 预计落点 (%.2f, %.2f)", tx, ty)
            return True

        # 收尾：用 map 位姿再量一次，残差分成"沿轴"和"侧向"两块补。
        # 关键是**沿用本段的轴向 ax**，不再用当前车头重新分解 ——
        # 每补一次轴向就换一次方向，车会在目标点周围画小折线，
        # 现场看就是"快到终点了还在反复扭"。
        if self.fix and allow_fix:
            self._trim(tx, ty, ax, tag)
        end = self.map_src.get(0.5)
        if end is not None:
            rospy.loginfo("    落点 (%.2f, %.2f)，残差 %.3fm",
                          end[0], end[1], math.hypot(tx - end[0], ty - end[1]))
        return True

    def _leg_plan(self, tx, ty, tag=''):
        """用栅格 A* 走一步。返回 True/False；None = 规划不了，退回 L 形。

        A* 只出路径，执行还是 Straight / Shifter —— 那两条控制律是实车调
        过的（Stanley 双闭环、0.7m 分段横移），换掉等于把验证过的东西丢了。
        规划层出问题最坏就是"路径不好走"，不会把车开歪。

        A* 的路径必须能拆成「沿车头直行 / 垂直车头横移」两种动作。车头只要
        在正交方向 ±14° 以内就拆得开（to_actions 里 0.25 的容差）；再斜就
        返回 None，让调用方走 L 形 —— 斜着车头硬套正交路径，实际会走成
        一条谁也不认识的折线。
        """
        p = self.map_src.get(1.0)
        if p is None:
            return None
        # 目标在车后就不走 A* 了。倒车本来就该直着倒（Straight 会自己沿轴
        # 闭环），而车尾 180° 是激光盲区，让规划器画一条"倒着绕障"的路线
        # 现场没人敢用 —— 交给原来的 L 形，它至少只走一条直线。
        bear = math.atan2(ty - p[1], tx - p[0])
        if abs(M.wrap_pi(bear - p[2])) > math.radians(100):
            rospy.loginfo("    目标在车后 %.0f°，走倒车（不用 A*）",
                          math.degrees(abs(M.wrap_pi(bear - p[2]))))
            return None
        scan = self.straight.scan if self.straight is not None else None
        self.planner.update_scan(p, scan)
        path, inf = self.planner.plan(p[0], p[1], tx, ty, p[2])
        if not path:
            rospy.loginfo("    A* 没规划出来（超出 %.0fm 窗口，或者真被堵死），"
                          "退回 L 形", self.planner.window * 2)
            return None
        acts = G.to_actions(G.simplify(path), p[2])
        if acts is None:
            rospy.loginfo("    A* 路径拆不成直行/横移，退回 L 形")
            return None
        if not acts:
            return True

        straight = math.hypot(tx - p[0], ty - p[1])
        total = sum(abs(v) for _, v in acts)
        rospy.loginfo("    A* %d 段 / 共 %.2fm（膨胀 %.2fm，窗口 %.0fms，"
                      "规划 %.0fms）", len(acts), total, inf,
                      self.planner.last_win_ms, self.planner.last_ms)
        if straight > 0.5 and total > straight * 2.5:
            rospy.logwarn("    绕得比较远：直线 %.1fm，实际要走 %.1fm（%.1f 倍）。"
                          "这段路中间确实堵，能接受就让它走",
                          straight, total, total / straight)
        for kind, val in acts:
            if M.STOP.is_set():
                return False
            if kind == 'straight':
                rospy.loginfo("    -> 直行 %+.2fm", val)
                if not self._to_along(val, p[2], tag):
                    rospy.logerr("    直行这段落没走成")
                    return False
            else:
                rospy.loginfo("    -> 横移 %+.2fm", val)
                self._square(p[2], '横移前')
                if not self.shift.run(0.0, val):
                    rospy.logerr("    横移这段落没走成")
                    return False
                self._square(p[2], '横移后')
        return True

    def _square(self, ax, tag=''):
        """把车头拨到 ax，偏差小于 1.2° 就不动。"""
        cur = self.map_src.get(0.5)
        if cur is None:
            return
        err = abs(M.wrap_pi(ax - cur[2]))
        if err <= math.radians(1.2):
            return
        rospy.loginfo("    %s摆正 %.1f°", tag, math.degrees(err))
        self.rot.to(ax, map_src=self.map_src)

    def _trim(self, tx, ty, ax, tag=''):
        """收尾微补：把残差拆成沿轴/侧向，各走一次，走完就收工（不递归）。"""
        end = self.map_src.get(0.5)
        if end is None:
            return False
        rest = math.hypot(tx - end[0], ty - end[1])
        if rest <= self.tol:
            return True
        c, s = math.cos(ax), math.sin(ax)
        ex, ey = tx - end[0], ty - end[1]
        du = c * ex + s * ey
        dv = -s * ex + c * ey
        rospy.loginfo("    残差 %.3fm（沿轴 %+.3f / 侧向 %+.3f），微补", rest, du, dv)
        if M.STOP.is_set():
            return False
        self._square(ax, '补位前')
        if abs(dv) >= TRIM_V_MIN:
            rospy.loginfo("    -> 补横移 %+.2fm", dv)
            self.shift.run(0.0, dv)
            self._square(ax, '补位后')
        if abs(du) >= TRIM_U_MIN:
            rospy.loginfo("    -> 补直行 %+.2fm", du)
            self.straight.along(du, ax, map_src=self.map_src)
        return True

    def go(self, pts):
        if not self.setup():
            return False
        t_all = 0.0
        for n, (tx, ty) in enumerate(pts, 1):
            if M.STOP.is_set():
                rospy.logwarn("急停，剩 %d 个点不走了", len(pts) - n + 1)
                return False
            rospy.loginfo("=" * 52)
            t0 = _now()
            ok = self._leg(tx, ty, tag='[%d/%d]' % (n, len(pts)))
            t_all += _now() - t0
            if not ok:
                rospy.logerr("[%d/%d] 没到 (%0.2f, %.2f)，后续点不走了",
                             n, len(pts), tx, ty)
                return False
        if not self.dry:
            rospy.loginfo("全部到点（%.1fs）", t_all)
        return True


def _now():
    import time
    return time.time()


# ---------------------------------------------------------------- 命令行
_PT_RE = re.compile(r'^\(?-?\d+(?:\.\d+)?[, ]-?\d+(?:\.\d+)?\)?$')


def _rescue_neg_pts(argv):
    """把 "-1.0,0.6" 这种负数开头的坐标从 argparse 的选项位置救出来。

    argparse 见到 '-' 开头就当选项名，`-p -1.0,0.6` 会报
    "expected at least one argument"。地图原点一旦不是 (0,0)，坐标基本
    都是负的，这个坑必踩。这里把所有坐标形态的 token 收集起来，统一
    拼成一个 `--pts a b c`（nargs='+' 重复给会互相覆盖，不能一个个给）。
    """
    out, pts = [], []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a in ('-p', '--pts', '--point'):
            i += 1
            while i < len(argv) and _PT_RE.match(argv[i]):
                pts.append(argv[i])
                i += 1
            continue
        if a.startswith('-') and _PT_RE.match(a):
            pts.append(a)
            i += 1
            continue
        out.append(a)
        i += 1
    if pts:
        out += ['--pts=%s' % p for p in pts]
    return out


def parse_pts(items):
    pts = []
    for s in items or []:
        s = s.strip().strip('()[]')
        for sep in (',', ' '):
            if sep in s:
                a, b = s.split(sep, 1)
                pts.append((float(a), float(b)))
                break
        else:
            raise SystemExit('点格式不对：%r，要 "x,y"' % s)
    return pts


def main():
    ap = argparse.ArgumentParser(description='静态导航（不用 move_base）')
    ap.add_argument('-p', '--pts', action='append', nargs='+', default=None,
                    help='目标点，形如 1.2,0.4；可给多个表示依次到点。'
                         '负数坐标写 -p=-1.0,0.6（不带 = 也行，脚本会自己救）')
    ap.add_argument('-m', '--mission', default=None,
                    help='读 mission_<name>.json 里每段的落点，依次走')
    ap.add_argument('--dry', action='store_true', help='只打印计划，不动车')
    ap.add_argument('--max', type=float, default=MAX_DIST_DEFAULT,
                    help='单次移动上限 m（默认 %.0f）' % MAX_DIST_DEFAULT)
    ap.add_argument('--tol', type=float, default=TOL_DEFAULT, help='到点容差 m')
    ap.add_argument('--shift-first', action='store_true',
                    help='先横移再直行（默认先直行）')
    ap.add_argument('--no-map-check', dest='use_map', action='store_false',
                    help='不做地图障碍检查')
    ap.add_argument('--no-fix', dest='fix', action='store_false',
                    help='不做收尾补位')
    ap.add_argument('--no-avoid', dest='avoid', action='store_false',
                    help='被挡就停，不自动横移让障')
    ap.add_argument('--side-step', type=float, default=0.35,
                    help='让障时单次横移多少 m（默认 0.35）')
    ap.add_argument('--side-need', type=float, default=0.90,
                    help='该侧净距至少多少才敢让 m（默认 0.90）')
    ap.add_argument('--tries', type=int, default=2,
                    help='一段内最多让几次（默认 2）')
    ap.add_argument('--no-plan', dest='plan', action='store_false',
                    help='不用栅格 A*，只走「先直行再横移」的 L 形')
    a = ap.parse_args(_rescue_neg_pts(sys.argv[1:]))

    # --pts 用 append + nargs='+'：既能 `-p a b`，也能 `--pts=a --pts=b`
    # （负数坐标只有"紧贴等号"这一种写法 argparse 才不当成选项）
    pts = parse_pts([x for grp in (a.pts or []) for x in grp])
    if a.mission:
        m = M.Mission(a.mission)
        extra = [(s['stop'][0], s['stop'][1]) for s in m.steps
                 if s.get('type') == 'rect_round']
        if not extra:
            raise SystemExit('任务 %s 里没有可用落点' % a.mission)
        pts = pts + extra
    if not pts:
        ap.error('至少给一个目标点：-p x,y  或  -m loop1')

    rospy.init_node('static_nav', anonymous=True)
    rospy.on_shutdown(lambda: M.STOP.set())

    nav = StaticNav(dry=a.dry, max_dist=a.max, shift_first=a.shift_first,
                    tol=a.tol, use_map=a.use_map, fix=a.fix,
                    avoid=a.avoid, side_step=a.side_step,
                    side_need=a.side_need, tries=a.tries, plan=a.plan)
    if a.dry:
        if not nav.setup():
            return 2
        rospy.loginfo("=" * 52)
        rospy.loginfo("[dry] 计划（不动车）")
        bad = False
        for it in nav.plan(pts):
            mode = '' if abs(it['v']) < TOL_DEFAULT else '（L 形）'
            msg = ("  %d -> (%.2f, %.2f)  轴向 %.0f°  沿轴 %+.2f  侧向 %+.2f"
                   "  共 %.2fm%s" % (it['i'], it['to'][0], it['to'][1],
                                    math.degrees(it['ax']), it['u'], it['v'],
                                    it['dist'], mode))
            if it.get('plan'):
                nact, tot, inf = it['plan']
                msg += '\n       A* → %d 段 / 实走 %.2fm（膨胀 %.2f）' % (
                    nact, tot, inf)
            elif it.get('plan_far'):
                msg += '\n       A* → 超出 %.0fm 窗口，这段走 L 形' % (
                    nav.planner.window * 2)
            elif it.get('plan_err'):
                msg += '\n       A* → 规划异常：%s' % it['plan_err']
            if it.get('bad'):
                rospy.logerr(msg + "   !! " + it['bad'])
                bad = True
            elif it.get('warn'):
                rospy.logwarn(msg + "   ! " + it['warn'])
            else:
                rospy.loginfo(msg)
        rospy.loginfo("[dry] %s", '有非法点，真跑会被拒' if bad else '全部通过')
        return 0

    ok = nav.go(pts)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
