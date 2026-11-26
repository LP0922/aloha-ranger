#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""横移角实测：底盘到底能不能走 90°。

代码里一直按 82° 走，是从前"PARALLEL 到不了 90°"的结论留下来的。
查驱动（ranger_messenger.cpp / ranger_params.hpp）：

  RangerMiniV2Params::max_steer_angle_parallel = 1.570 rad = 89.95°
  linear.y != 0                       -> PARALLEL（和 linear.x 无关）
  steer = atan(vy / vx)，超出上限才截断

也就是说 82° 是脚本自己卡的，不是底盘的限制。

这个脚本按指定角度发一段定距横移，用底盘 odom 量**实际位移方向**，
直接告诉你车到底走了多少度。82 / 89 / 90 各跑一次就有答案。

跑法：
  python3 ~/iqr/test_shift90.py --side right --check      # 只看，不动车
  python3 ~/iqr/test_shift90.py --side right --dist 0.30 --angle 90
  python3 ~/iqr/test_shift90.py --side both              # 82 / 90 各一次，自动对比

不连 ROS 时不发指令；动车前确认左右各留出 --dist + 30cm 空间。
"""

import argparse
import math
import sys
import time

try:
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
except Exception as e:                     # 没 source ROS 时给句人话
    print("没有 rospy（%s）—— 先 source /opt/ros/noetic/setup.bash" % e)
    sys.exit(1)

try:
    from ranger_msgs.msg import MotionState
except Exception:
    MotionState = None

ODOM_TOPIC = '/ranger_base_node/odom'
VX_MIN = 0.0002                           # 和 mission.py 的 SHIFT_VX_MIN 一致
YAW_MAX = 8.0                             # 车身跟着转超过这个角度就停
TOL = 0.01                                # 到位容差
MODE_NAME = {0: 'DUAL_ACKERMAN', 1: 'PARALLEL', 2: 'SPINNING', 3: 'SIDE_SLIP'}


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


class ShiftTest(object):

    def __init__(self):
        self.odom = None
        self.mode = None
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        for t in ('/ranger_base_node/odom', '/ranger_node/odom', '/odom'):
            rospy.Subscriber(t, Odometry, self._odom_cb, queue_size=5)
        if MotionState is not None:
            rospy.Subscriber('/motion_state', MotionState,
                             self._mode_cb, queue_size=20)

    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y,
                     math.atan2(2.0 * (p.orientation.w * p.orientation.z +
                                       p.orientation.x * p.orientation.y),
                                1.0 - 2.0 * (p.orientation.y ** 2 +
                                             p.orientation.z ** 2)))

    def _mode_cb(self, msg):
        self.mode = msg.motion_mode

    def wait(self, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            if self.odom is not None:
                return True
            rospy.sleep(0.05)
        return False

    def stop(self, n=8):
        z = Twist()
        for _ in range(n):
            self.pub.publish(z)
            time.sleep(0.02)

    def run(self, side, dist, angle, speed):
        """按 angle 发一段 dist 米横移，返回实测结果 dict。"""
        sign = 1.0 if side == 'left' else -1.0
        vx = speed * math.cos(math.radians(angle))
        vy = sign * speed * math.sin(math.radians(angle))
        if abs(vx) < VX_MIN:
            vx = VX_MIN

        x0, y0, yaw0 = self.odom
        print("")
        print("  目标：%s %.2fm，方向 %+.1f°  (vx=%+.4f vy=%+.4f)"
              % ('左' if sign > 0 else '右', dist, sign * angle, vx, vy))
        print("  起步位姿 (%.3f, %.3f, %+.1f°)"
              % (x0, y0, math.degrees(yaw0)))

        rate = rospy.Rate(50)
        t0 = time.time()
        timeout = dist / max(speed, 0.05) * 5.0 + 10.0
        moved = 0.0
        reason = '循环退出'

        while not rospy.is_shutdown():
            if time.time() - t0 > timeout:
                reason = '超时'
                break
            x, y, yaw = self.odom
            dx, dy = x - x0, y - y0
            c, s = math.cos(yaw0), math.sin(yaw0)
            along = sign * (-s * dx + c * dy)      # 起步车头系 y 轴
            dyaw = math.degrees(wrap_pi(yaw - yaw0))
            moved = along

            if abs(dyaw) > YAW_MAX:
                reason = '车身跟着转了 %.1f°' % dyaw
                break
            if along > dist + 0.20:
                reason = '冲过头 %.2fm' % along
                break
            if along < -0.05:
                reason = '往反方向跑了 %.2fm' % -along
                break

            remain = dist - along
            if remain <= TOL:
                reason = '到位'
                break

            v = speed if remain > 0.10 else max(0.04, speed * 0.5)
            cmd = Twist()
            cmd.linear.x = vx * v / speed
            cmd.linear.y = vy * v / speed
            cmd.angular.z = 0.0
            self.pub.publish(cmd)
            rate.sleep()

        self.stop()
        rospy.sleep(0.3)

        x1, y1, yaw1 = self.odom
        dx, dy = x1 - x0, y1 - y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        fwd = c * dx + s * dy                  # 起步车头系 x 轴（纵向）
        lat = -s * dx + c * dy                 # 起步车头系 y 轴（横向）
        real = math.degrees(math.atan2(lat, fwd))
        total = math.hypot(dx, dy)

        return {
            'side': side, 'angle': angle, 'reason': reason,
            'target': dist, 'total': total,
            'lat': lat, 'fwd': fwd, 'real': real,
            'dyaw': math.degrees(wrap_pi(yaw1 - yaw0)),
            'mode': self.mode,
        }


def report(r):
    tgt = r['angle'] if r['side'] == 'left' else -r['angle']
    print("  实测方向 %+.1f°（目标 %+.1f°，差 %+.1f°）"
          % (r['real'], tgt, r['real'] - tgt))
    print("  位移 %.3fm：横向 %+.3f，纵向 %+.3f"
          % (r['total'], r['lat'], r['fwd']))
    print("  朝向变化 %+.2f°   模式 %s   结束原因 %s"
          % (r['dyaw'], MODE_NAME.get(r['mode'], r['mode']), r['reason']))
    print("")


def main():
    ap = argparse.ArgumentParser(description="测底盘横移到底能走多少度")
    ap.add_argument('--side', default='right', choices=['left', 'right', 'both'],
                    help="往哪边横移（默认 right）")
    ap.add_argument('--dist', type=float, default=0.30,
                    help="横移距离 m（默认 0.30，别给太大）")
    ap.add_argument('--angle', type=float, default=90.0,
                    help="要测的方向角 度（默认 90 = 正侧移）。vx 会被抬到 "
                         "SHIFT_VX_MIN，实际落在 89.93°")
    ap.add_argument('--speed', type=float, default=0.10,
                    help="横移速度 m/s（默认 0.10）")
    ap.add_argument('--yes', action='store_true', help="跳过确认")
    ap.add_argument('--check', action='store_true',
                    help="只看 odom 和将要发出去的速度，不动车")
    a = ap.parse_args()

    rospy.init_node('test_shift90', anonymous=True)
    t = ShiftTest()
    if not t.wait(5.0):
        print("5 秒内没收到底盘 odom —— /ranger_base_node 起了吗？")
        return 1

    if a.check:
        sign = 1.0 if a.side != 'right' else -1.0
        vx = a.speed * math.cos(math.radians(a.angle))
        vy = sign * a.speed * math.sin(math.radians(a.angle))
        print("底盘 odom  (%.3f, %.3f, %+.1f°)"
              % (t.odom[0], t.odom[1], math.degrees(t.odom[2])))
        print("当前模式   %s" % MODE_NAME.get(t.mode, t.mode))
        print("将发指令   vx=%+.4f  vy=%+.4f  (方向 %+.1f°，速度 %.2f m/s)"
              % (vx, vy, math.degrees(math.atan2(vy, vx)), a.speed))
        print("这里不动车。去掉 --check 才会真的走。")
        return 0

    sides = ['left', 'right'] if a.side == 'both' else [a.side]
    angles = [82.0, 90.0] if a.side == 'both' else [a.angle]

    if not a.yes:
        print("")
        print("  即将横移：%s，每次 %.2fm，速度 %.2fm/s"
              % ('/'.join(sides), a.dist, a.speed))
        print("  确认左右各留 %.1fm 空间，车身不会碰到东西。" % (a.dist + 0.3))
        print("  3 秒后开始，Ctrl+C 随时停。")
        for i in (3, 2, 1):
            print("  %d..." % i)
            rospy.sleep(1.0)

    rows = []
    try:
        for side in sides:
            for ang in angles:
                rows.append(t.run(side, a.dist, ang, a.speed))
                report(rows[-1])
    except KeyboardInterrupt:
        t.stop()
        print("\n中断，已停车。")
        return 0

    if len(rows) > 1:
        print("=" * 62)
        print("  对比")
        print("  %-6s %-8s %-10s %-10s %-8s" %
              ('方向', '指令角', '实测角', '纵向漂移', '朝向变化'))
        for r in rows:
            print("  %-6s %-8.1f %-10.1f %-10.3f %-8.2f"
                  % (r['side'], r['angle'], r['real'], r['fwd'], r['dyaw']))
        print("")
        best = max(rows, key=lambda r: abs(r['real']))
        print("  最接近侧移的是指令 %.0f°，实测 %.1f°"
              % (best['angle'], best['real']))
        print("  实测角 ≈ 指令角 -> 底盘能吃下这个角度，代码就按它给。")
        print("  实测角明显小于指令角 -> 底盘在 steer 上截断了，按实测值回填。")
    return 0


if __name__ == '__main__':
    sys.exit(main())
