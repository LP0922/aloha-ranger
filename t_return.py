#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_return.py —— 只用假底盘验证 mission.Runner._return_to 的几何与符号。

不启节点、不发话题、车不动。假底盘按"指令走多少就是多少 + 几毫米误差"，
用来确认：
  · 侧向偏、沿轴偏、车头偏，是不是真的被搬回 A；
  · 偏差太大（车还在 B）时会不会拒绝，而不是自己跑一大段；
  · 车头偏超过 12° 时会不会拒绝（那是要人摆车的）。

用法（车上）：
    source /opt/ros/noetic/setup.bash && source ~/agilex_ws/devel/setup.bash
    python3 ~/iqr/t_return.py
"""
import math
import random
import types

import mission as M


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class FakePose(object):
    """假 map 位姿源：get() 返回当前 (x, y, yaw)，get_stamped 多一个戳。"""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, noise=0.002, seed=1):
        self.x, self.y, self.yaw = x, y, yaw
        self.noise = noise
        self.rnd = random.Random(seed)
        self.t = 0.0

    def get(self, timeout=0.5, quiet=False):
        self.t += 1.0
        return (self.x + self.rnd.gauss(0, self.noise),
                self.y + self.rnd.gauss(0, self.noise),
                self.yaw + self.rnd.gauss(0, self.noise * 0.3))

    def get_stamped(self, timeout=0.5, quiet=False):
        p = self.get()
        return (p[0], p[1], p[2], self.t)

    def wait(self, timeout=0.5):
        return self.get()


class FakeStraight(object):
    def __init__(self, pose, err=0.004):
        self.pose = pose
        self.err = err
        self.calls = []

    def along(self, dist, ax, map_src=None, line=None):
        self.calls.append(('along', dist, ax, line))
        d = dist + self.pose.rnd.gauss(0, self.err)
        self.pose.x += d * math.cos(ax)
        self.pose.y += d * math.sin(ax)
        return True


class FakeShift(object):
    def __init__(self, pose, err=0.003):
        self.pose = pose
        self.err = err
        self.calls = []

    def run(self, dx, dy):
        self.calls.append(('shift', dx, dy))
        d = dy + self.pose.rnd.gauss(0, self.err)
        # 车体系：dx 沿车头，dy 左侧
        self.pose.x += -math.sin(self.pose.yaw) * d + math.cos(self.pose.yaw) * dx
        self.pose.y += math.cos(self.pose.yaw) * d + math.sin(self.pose.yaw) * dx
        return True


class FakeRot(object):
    def __init__(self, pose, max_deg=None):
        self.pose = pose
        self.calls = []

    def to(self, ax, max_deg=None, map_src=None):
        err = wrap(ax - self.pose.yaw)
        self.calls.append(('rot', err))
        if abs(err) > M.AXIS_ALIGN_MAX:
            return False
        self.pose.yaw = ax
        return True


def make_runner(pose):
    R = types.SimpleNamespace(dry=False, map_src=pose,
                              shift=FakeShift(pose), straight=FakeStraight(pose),
                              rot=FakeRot(pose))
    R._square_up = types.MethodType(M.Runner._square_up, R)
    R._return_to = types.MethodType(M.Runner._return_to, R)
    return R


def case(name, dx, dy, dyaw_deg, ax_deg=0.0, expect_ok=True, max_off=None):
    ax = math.radians(ax_deg)
    # 车停在 A 的偏移处
    p = FakePose(0.0 + dx, 0.0 + dy, ax + math.radians(dyaw_deg))
    R = make_runner(p)
    ok = R._return_to(0.0, 0.0, ax, tag='测试', max_off=max_off)
    rest = math.hypot(p.x, p.y)
    head = math.degrees(wrap(ax - p.yaw))
    moved = (len(R.shift.calls) + len(R.straight.calls))
    flag = 'OK ' if (ok == expect_ok) else '!! '
    print('  %s%-34s 返回 %-5s 残差 %5.1fcm 车头 %+4.1f° 动作 %d 次'
          % (flag, name, str(ok), rest * 100, head, moved))
    return ok == expect_ok and (not expect_ok or rest < 0.02)


def main():
    print(__doc__)
    print('=' * 74)
    print('  A 在 (0,0)，轴向 0°；下表是"车实际停在哪 / 车头多少"，看能不能搬回去\n')

    good = []
    good.append(case('就在 A，车头正', 0.00, 0.00, 0.0))
    good.append(case('侧偏 15cm', 0.00, 0.15, 0.0))
    good.append(case('侧偏 -22cm', 0.00, -0.22, 0.0))
    good.append(case('前冲 18cm', 0.18, 0.00, 0.0))
    good.append(case('落后 12cm', -0.12, 0.00, 0.0))
    good.append(case('侧 12cm + 前 9cm + 车头 7°', 0.09, 0.12, 7.0))
    good.append(case('侧 30cm + 车头 -9°', 0.00, 0.30, -9.0))
    good.append(case('轴向 30° 时侧偏 20cm', 0.00, 0.20, 0.0, ax_deg=30.0))
    good.append(case('车头偏 5°、位置没错', 0.00, 0.00, 5.0))

    print('\n  该拒绝的：')
    good.append(case('车还停在 B（1.83m）', 1.83, 0.0, 0.0, expect_ok=False))
    good.append(case('车头偏 20°（要人摆）', 0.02, 0.02, 20.0, expect_ok=False))

    print('\n  显式「回 A」按钮（max_off 放宽到单次上限 6m）：')
    good.append(case('停在 C：侧移 1.16m + 轴 0.9m', 0.90, 1.16, 3.0,
                     max_off=6.0))
    good.append(case('停在 B：沿轴 1.83m', 1.83, 0.0, 0.0, max_off=6.0))

    print('\n  合计 %d/%d 通过\n' % (sum(1 for g in good if g), len(good)))
    print('  说明：动作次数 = 横移次数 + 直行次数。位置本来就对时应该只摆车头；')
    print('        位置偏了才是"横移一次 + 直行一次"。')
    return 0 if all(good) else 1


if __name__ == '__main__':
    raise SystemExit(main())
