#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_avoid.py —— 只验 L1 让障的判断逻辑，不动车

做法：把 static_nav 里的 straight / shift / 位姿源全换成假的，喂合成激光
（前 / 左 / 右三个方向各给一个距离），看它：
  · 会不会往更空的一侧让
  · 让多少（受 --side-step 和该侧净距共同限制）
  · 两侧都窄时是不是拒绝
  · 不是"被挡"导致的失败会不会误让
  · 累计让开量有没有守住上限

跑法:
  python3 ~/iqr/t_avoid.py
不需要雷达/地图，只需要 roscore 在（rospy.init_node 用）。
"""
import math
import sys

import rospy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/agilex/iqr')
import mission as M
import static_nav as SN


def make_scan(front, left, right, n=720):
    m = LaserScan()
    m.angle_min = -math.pi
    m.angle_increment = 2.0 * math.pi / n
    m.range_min = 0.6
    m.range_max = 100.0
    r = []
    for i in range(n):
        deg = -180.0 + i * 360.0 / n
        if abs(deg) <= 25:
            d = front
        elif 40 <= deg <= 140:
            d = left
        elif -140 <= deg <= -40:
            d = right
        else:
            d = 5.0
        r.append(d)
    m.ranges = r
    return m


class FakeStraight(object):
    """直行永远"被挡"（along 返回 False），但保留真的净距算法。"""
    _clear_ahead = M.BaseMover._clear_ahead

    def __init__(self, scan):
        self.scan = scan

    def along(self, dist, ax, map_src=None, line=None):
        return False


class FakeStraightOK(FakeStraight):
    def along(self, dist, ax, map_src=None, line=None):
        return True


class FakeShift(object):
    def __init__(self, ok=True):
        self.calls = []
        self.ok = ok

    def run(self, dx, dy):
        self.calls.append((dx, dy))
        return self.ok


class FakePose(object):
    frame = 'map'

    def get(self, timeout=0.5, quiet=False):
        return (0.0, 0.0, 0.0)

    def get_stamped(self, timeout=0.5, quiet=False):
        return (0.0, 0.0, 0.0, rospy.Time.now().to_sec())


def build(scan, shift=True):
    n = SN.StaticNav()
    n.straight = FakeStraight(scan)
    n.shift = FakeShift() if shift is True else shift
    n.map_src = FakePose()
    # 让障逻辑现在在 mission.LineWalker 里（static_nav 和 Runner 共用一份），
    # 手搭的实例不会走 setup()，得自己把它接上。
    n.walker = M.LineWalker(n.straight, n.shift, n.map_src,
                            avoid=n.avoid, side_step=n.side_step,
                            side_need=n.side_need,
                            side_budget=n.side_budget, tries=n.tries)
    return n


def main():
    rospy.init_node('t_avoid', anonymous=True, disable_signals=True)
    fails = []

    def chk(name, cond, extra=''):
        print('  %s %s %s' % ('[OK]' if cond else '[!!]', name, extra))
        if not cond:
            fails.append(name)

    print('=== 1. 前方 0.5m 挡住，左边 3m、右边 0.6m ===')
    n = build(make_scan(0.50, 3.0, 0.60))
    ok = n._sidestep(True, '')
    calls = n.shift.calls
    chk('让开成功', ok)
    chk('往左（dy>0）', bool(calls) and calls[0][1] > 0, str(calls))
    chk('横移 0.35m', bool(calls) and abs(abs(calls[0][1]) - 0.35) < 1e-6,
        str(calls))

    print('=== 2. 两边都只有 0.6m（比 side_need=0.9 窄）===')
    n = build(make_scan(0.50, 0.60, 0.60))
    ok = n._sidestep(True, '')
    chk('拒绝让障', not ok)
    chk('没有发横移', not n.shift.calls, str(n.shift.calls))

    print('=== 3. 左侧只有 0.95m：让步被净距压到 0.50 以内 ===')
    n = build(make_scan(0.50, 0.95, 0.30))
    ok = n._sidestep(True, '')
    calls = n.shift.calls
    chk('让开成功', ok)
    chk('不超过 0.50m', bool(calls) and abs(calls[0][1]) <= 0.50 + 1e-6,
        str(calls))

    print('=== 4. 直行失败但不是被挡（前方 6m 空）——不该乱让 ===')
    n = build(make_scan(6.0, 6.0, 6.0))
    ok = n._to_along(1.0, 0.0, '[4]')
    chk('返回失败', not ok)
    chk('没有横移', not n.shift.calls, str(n.shift.calls))

    print('=== 5. 被挡 + 让两次就够（第二次直行成功）===')
    scan = make_scan(0.50, 3.0, 0.30)
    n = build(scan)
    state = {'n': 0}

    class Once(FakeStraight):
        def along(self, dist, ax, map_src=None, line=None):
            state['n'] += 1
            return state['n'] >= 2
    n.straight = Once(scan)
    n.walker.straight = n.straight      # 换了 straight 要同步给 walker
    ok = n._to_along(1.0, 0.0, '[5]')
    chk('最终到位', ok)
    chk('只让了 1 次', len(n.shift.calls) == 1, str(n.shift.calls))

    print('=== 6. 累计让开上限 1.0m（每次 0.35 最多两次）===')
    n = build(make_scan(0.50, 6.0, 0.30))
    r = [n._sidestep(True, '') for _ in range(4)]
    chk('前两次成功', r[0] and r[1], str(r))
    chk('第三次被上限拦下', not r[2], str(r))
    chk('只发了 2 次横移', len(n.shift.calls) == 2, str(n.shift.calls))
    chk('累计 %.2fm <= 1.0' % abs(n.walker.lat_used),
        abs(n.walker.lat_used) <= 1.0 + 1e-6)

    print('=== 7. 横移本身失败（被打断）——不记入已让量 ===')
    n = build(make_scan(0.50, 3.0, 0.30), shift=FakeShift(ok=False))
    ok = n._sidestep(True, '')
    chk('返回失败', not ok)
    chk('lat_used 仍是 0', abs(n.walker.lat_used) < 1e-9,
        '%.3f' % n.walker.lat_used)

    print()
    if fails:
        print('失败 %d 项：%s' % (len(fails), ', '.join(fails)))
        return 1
    print('全部通过（车没有动，横移都是假对象记录的）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
