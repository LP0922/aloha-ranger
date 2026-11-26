#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
side_probe.py -- 验证 PARALLEL 斜行/横移是否真的生效（单次、单档）

做的事:
  1. 等 /scan_full，检查前方净距
  2. 记录底盘自带 odom (/ranger_base_node/odom) 起始位姿
  3. 以 20Hz 发 cmd_vel: linear.x = --vx, linear.y = --vy
  4. 持续 --dur 秒后发零速，再观察 1 秒
  5. 打印 motion_mode 序列与实际位移（换算到车身系）

判据:
  mode 出现 1        -> 固件认 PARALLEL
  |dy_body| 明显 >0  -> 真的横移了
  |dyaw| ~ 0         -> 朝向锁死
  |dx_body| ~ 0      -> 纵向没怎么窜

用法:
  python3 ~/iqr/side_probe.py --vy 0.03 --dur 1.0
  python3 ~/iqr/side_probe.py --vy 0.06 --dur 1.2
  python3 ~/iqr/side_probe.py --vy -0.06 --dur 1.2    # 反方向

安全:
  前方 <0.5m 直接拒绝启动；位移 >0.6m 自动停；Ctrl+C 一定发零速。
"""
import argparse
import math
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ranger_msgs.msg import MotionState
from sensor_msgs.msg import LaserScan


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Probe(object):
    def __init__(self, args):
        self.args = args
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.modes = []          # [(t, mode)]
        self.odom = None         # 最新 odom
        self.front = 99.0
        self.scan_ok = False
        self._stop = False

        rospy.Subscriber('/motion_state', MotionState, self._mode_cb, queue_size=20)
        rospy.Subscriber('/ranger_base_node/odom', Odometry, self._odom_cb, queue_size=5)
        rospy.Subscriber('/scan_full', LaserScan, self._scan_cb, queue_size=2)

    # ---------- 回调 ----------
    def _mode_cb(self, msg):
        t = time.time()
        if not self.modes or self.modes[-1][1] != msg.motion_mode:
            self.modes.append((t, msg.motion_mode))

    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _scan_cb(self, msg):
        self.scan_ok = True
        best = 99.0
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if -0.4 <= a <= 0.4 and msg.range_min < r < msg.range_max:
                if r < best:
                    best = r
        self.front = best

    # ---------- 工具 ----------
    def zero(self):
        self.pub.publish(Twist())

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            if rospy.is_shutdown():
                return False
            rospy.sleep(0.05)
        rospy.logerr("等待超时: %s", what)
        return False

    def run(self):
        a = self.args
        if not self.wait(lambda: self.scan_ok, 6.0, '/scan_full'):
            return 1
        if not self.wait(lambda: self.odom is not None, 6.0, '/ranger_base_node/odom'):
            return 1

        if self.front < 0.5:
            rospy.logerr("前方 %.2fm 太近，拒绝启动。", self.front)
            return 2

        angle = math.degrees(math.atan2(a.vy, a.vx))
        speed = math.hypot(a.vx, a.vy)
        rospy.loginfo("目标: vx=%.3f vy=%.3f -> 斜角 %+.1f°, 总速度 %.3f m/s, 持续 %.1fs",
                      a.vx, a.vy, angle, speed, a.dur)
        rospy.loginfo("起始 odom: x=%.4f y=%.4f yaw=%.1f°, 前方净距 %.2fm",
                      self.odom[0], self.odom[1], math.degrees(self.odom[2]),
                      self.front)
        rospy.loginfo("3 秒后开始，Ctrl+C 立即停")

        for i in (3, 2, 1):
            print("  %d..." % i)
            rospy.sleep(1.0)

        p0 = self.odom
        t0 = time.time()

        # 一条独立的看护线程：位移超限就打断
        def guard():
            while not self._stop:
                if self.odom is not None:
                    d = math.hypot(self.odom[0] - p0[0], self.odom[1] - p0[1])
                    if d > 0.6:
                        rospy.logerr("位移 %.2fm 超过 0.6m，紧急停止", d)
                        self._stop = True
                rospy.sleep(0.05)
        threading.Thread(target=guard, daemon=True).start()

        rate = rospy.Rate(20)
        cmd = Twist()
        cmd.linear.x = a.vx
        cmd.linear.y = a.vy
        while time.time() - t0 < a.dur and not self._stop and not rospy.is_shutdown():
            self.pub.publish(cmd)
            rate.sleep()

        self._stop = True
        self.zero()
        for _ in range(5):
            self.zero()
            rospy.sleep(0.04)

        rospy.sleep(0.8)
        p1 = self.odom

        # ---- 位移换算到车身系（用起始朝向）----
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        c, s = math.cos(p0[2]), math.sin(p0[2])
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        dyaw = math.degrees(math.atan2(math.sin(p1[2] - p0[2]),
                                       math.cos(p1[2] - p0[2])))
        dist = math.hypot(dx, dy)
        actual = math.degrees(math.atan2(by, bx)) if dist > 1e-4 else 0.0

        print("")
        print("=" * 54)
        print("  motion_mode 序列:")
        for t, m in self.modes:
            print("    +%.2fs  mode=%d %s" % (t - t0, m,
                  {0: '(DUAL_ACKERMAN)', 1: '(PARALLEL)',
                   2: '(SPINNING)', 3: '(SIDE_SLIP)'}.get(m, '')))
        print("")
        print("  位移(车身系): 纵向 %+.4f m   横向 %+.4f m" % (bx, by))
        print("  实际方向: %+.1f°   指令方向: %+.1f°   误差: %+.1f°"
              % (actual, angle, actual - angle))
        print("  朝向变化: %+.2f°" % dyaw)
        print("  总位移: %.4f m" % dist)
        print("=" * 54)

        if not any(m in (1, 3) for _, m in self.modes):
            print("  结论: 固件没有进入 PARALLEL，横移不可用")
        elif abs(by) < 0.005:
            print("  结论: 模式对了但几乎没位移，可能机械限位或没动")
        else:
            print("  结论: PARALLEL 生效，横向 %.4fm / %.1fs" % (by, a.dur))
        return 0


def main():
    ap = argparse.ArgumentParser(description='验证 PARALLEL 斜行横移是否生效')
    ap.add_argument('--vx', type=float, default=0.01,
                    help='纵向分量 m/s（默认 0.01，必须正的小量）')
    ap.add_argument('--vy', type=float, default=0.03,
                    help='横向分量 m/s（默认 0.03；正=左，负=右）')
    ap.add_argument('--dur', type=float, default=1.0,
                    help='持续时间 s（默认 1.0）')
    args = ap.parse_args()

    if args.vx <= 0:
        ap.error("--vx 必须为正的小量（如 0.01），负值会让符号绕晕")
    ang = math.degrees(math.atan2(args.vy, args.vx))
    if abs(ang) > 88.0:
        ap.error("斜角 %.1f° 太接近 90°，把 --vx 调大一点" % ang)

    rospy.init_node('side_probe', anonymous=True)
    node = Probe(args)
    try:
        return node.run()
    except KeyboardInterrupt:
        node.zero()
        for _ in range(3):
            node.zero()
            rospy.sleep(0.05)
        print("\n中断，已停车。")
        return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
