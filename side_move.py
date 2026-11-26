#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
side_move.py -- 定距横移（PARALLEL 模式，朝向锁死）

和 side_probe.py 的区别：probe 按"时间"跑，只用来看模式认不认；
side_move 按"距离"跑，用底盘 odom 闭环，走到指定距离自动停。

原理:
  发 linear.x = 0.01, linear.y = ±vy
  -> ranger_messenger.cpp:384  linear.y≠0 且 linear.x≠0  -> PARALLEL
  -> :419  steer = atan(vy/vx)，四轮同向转过去
  -> 底盘沿该方向平移，朝向锁死（实测 1 米内变化 < 2°）
  每 20ms 读 /ranger_base_node/odom（PARALLEL 下走 ParallelModel，
  横移能正确积分），投影到起始车头朝向的车身系 y 轴得到已走距离。

用法:
  python3 ~/iqr/side_move.py --dir right --dist 1.0
  python3 ~/iqr/side_move.py --dir left  --dist 0.5
  python3 ~/iqr/side_move.py --dir right --dist 1.0 --speed 0.15
  python3 ~/iqr/side_move.py --dir right --dist 1.0 --dry-run

安全:
  1. 出发前测目标方向净距，不足 dist+0.50m 直接拒绝
  2. 行进中目标方向净距 < 0.35m 立即停
  3. 朝向变化 > 8° 停（说明 PARALLEL 没锁住，继续走会蹭墙）
  4. 已走距离 > dist+0.50m 停（失控保护）
  5. 总时长 > dist/speed*4 + 20s 停
  6. Ctrl+C / 异常退出都连发零速
"""
import argparse
import math
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ranger_msgs.msg import MotionState
from sensor_msgs.msg import LaserScan


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


class SideMover(object):

    def __init__(self, args):
        self.args = args
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.odom = None
        self.rf2o = None
        self.mode = None
        self.scan = None
        self.scan_t = 0.0
        self.modes = []

        rospy.Subscriber('/ranger_base_node/odom', Odometry,
                         self._odom_cb, queue_size=5)
        rospy.Subscriber('/odom', Odometry, self._rf2o_cb, queue_size=5)
        rospy.Subscriber('/motion_state', MotionState,
                         self._mode_cb, queue_size=20)
        rospy.Subscriber('/scan_full', LaserScan, self._scan_cb, queue_size=2)

    # ---------------- 回调 ----------------
    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _rf2o_cb(self, msg):
        p = msg.pose.pose
        self.rf2o = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _mode_cb(self, msg):
        self.mode = msg.motion_mode
        if not self.modes or self.modes[-1][1] != msg.motion_mode:
            self.modes.append((time.time(), msg.motion_mode))

    def _scan_cb(self, msg):
        self.scan = msg
        self.scan_t = time.time()

    # ---------------- 工具 ----------------
    def zero(self, n=6):
        z = Twist()
        for _ in range(n):
            self.pub.publish(z)
            rospy.sleep(0.03)

    def wall_dist(self, a0, a1):
        """[a0, a1] 扇区内的最近距离，无数据返回 99。"""
        if self.scan is None or time.time() - self.scan_t > 0.5:
            return 99.0
        m = self.scan
        best = 99.0
        for i, r in enumerate(m.ranges):
            ang = m.angle_min + i * m.angle_increment
            if a0 <= ang <= a1 and m.range_min < r < m.range_max and r < best:
                best = r
        return best

    def side_dist(self, right):
        """车身右侧 / 左侧最近距离（±90°±0.35rad 扇区）。"""
        if right:
            return min(self.wall_dist(-2.10, -1.22), self.wall_dist(-1.92, -1.22))
        return min(self.wall_dist(1.22, 2.10), self.wall_dist(1.22, 1.92))

    # ---------------- 主流程 ----------------
    def run(self):
        a = self.args
        sign = -1.0 if a.dir == 'right' else 1.0   # linear.y 的符号
        label = '右' if a.dir == 'right' else '左'

        # ---- 1. 等传感器 ----
        t0 = time.time()
        while time.time() - t0 < 8.0:
            if self.odom is not None and self.scan is not None:
                break
            if rospy.is_shutdown():
                return 1
            rospy.sleep(0.05)
        if self.odom is None:
            rospy.logerr("拿不到 /ranger_base_node/odom，底盘没起？")
            return 1
        if self.scan is None:
            rospy.logerr("拿不到 /scan_full。先跑 "
                         "roslaunch ranger_bringup scan_full.launch")
            return 1

        # ---- 2. 空间检查 ----
        clear = self.side_dist(right=(a.dir == 'right'))
        need = a.dist + 0.50
        rospy.loginfo("向%s移 %.2fm | 目标方向净距 %.2fm（需要 ≥ %.2fm）",
                      label, a.dist, clear, need)
        if clear < need:
            rospy.logerr("净距不足，拒绝启动。差 %.2fm。", need - clear)
            return 2
        if clear >= 90.0:
            rospy.logwarn("目标方向没有回波（空旷或有吸光面），"
                          "无法监护，仅靠 odom 闭环")

        p0 = self.odom
        rospy.loginfo("起始位姿: (%.3f, %.3f, %.1f°)",
                      p0[0], p0[1], math.degrees(p0[2]))
        r0 = self.rf2o
        rospy.loginfo("指令: linear.x=0.01, linear.y=%+.3f（%s侧），"
                      "巡航 %.2f m/s", sign * a.speed, label, a.speed)

        if a.dry_run:
            rospy.loginfo("[dry-run] 不会动车。预计耗时 %.1f~%.1f 秒",
                          a.dist / a.speed, a.dist / a.speed * 2.5)
            return 0

        # ---- 3. 倒计时 ----
        if not a.no_delay:
            print("")
            print("  向%s横移 %.2fm，车头朝向锁死" % (label, a.dist))
            print("  确认%s侧无人无线缆！Ctrl+C 立即停" % label)
            print("")
            try:
                for i in (3, 2, 1):
                    print("  %d..." % i)
                    rospy.sleep(1.0)
            except KeyboardInterrupt:
                print("\n已取消。")
                return 0

        # ---- 4. 运动 ----
        speed = min(a.speed, 0.30)
        rate = rospy.Rate(20)
        t_start = time.time()
        timeout = a.dist / max(speed, 0.05) * 4.0 + 20.0
        p0 = self.odom          # 重新取一次，倒计时期间可能微动
        yaw0 = p0[2]
        last_log = 0.0
        ok = False
        reason = ''

        rospy.loginfo("开始横移。目标 %.2fm", a.dist)

        while not rospy.is_shutdown():
            if time.time() - t_start > timeout:
                reason = '超时'
                break
            if self.odom is None:
                rate.sleep()
                continue

            x, y, yaw = self.odom
            # 投影到起始车头朝向的车身系
            dx, dy = x - p0[0], y - p0[1]
            c, s = math.cos(yaw0), math.sin(yaw0)
            by = -s * dx + c * dy
            progress = sign * by          # 目标方向已走的距离（正数）

            dyaw = abs(math.degrees(wrap_pi(yaw - yaw0)))
            if dyaw > 8.0:
                reason = '朝向偏了 %.1f°（PARALLEL 没锁住）' % dyaw
                break

            if progress > a.dist + 0.50:
                reason = '冲过头（已走 %.2fm）' % progress
                break

            remain = a.dist - progress
            if remain <= a.tol:
                ok = True
                break

            clr = self.side_dist(right=(a.dir == 'right'))
            if clr < 0.35:
                reason = '目标方向只剩 %.2fm' % clr
                break

            # 分段：远段巡航，中段减半，近段微调
            if remain > 0.25:
                v = speed
            elif remain > 0.10:
                v = max(0.06, speed * 0.4)
            else:
                v = 0.05

            cmd = Twist()
            cmd.linear.x = 0.01
            cmd.linear.y = sign * v
            cmd.angular.z = 0.0
            self.pub.publish(cmd)

            if time.time() - last_log > 0.5:
                rospy.loginfo(
                    "横移中 | 已走 %.3f/%.2f m | 剩余 %.3f m | "
                    "v=%.3f | 朝向偏 %+.1f° | 净距 %.2fm | mode=%s",
                    progress, a.dist, max(remain, 0.0), v,
                    math.degrees(wrap_pi(yaw - yaw0)), clr,
                    self.mode)
                last_log = time.time()

            rate.sleep()

        # ---- 5. 停车 ----
        self.zero()
        rospy.sleep(0.8)

        # ---- 6. 结算 ----
        p1 = self.odom
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        c, s = math.cos(yaw0), math.sin(yaw0)
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        final = sign * by
        dyaw = math.degrees(wrap_pi(p1[2] - yaw0))
        elapsed = time.time() - t_start

        # rf2o 增量做交叉校验
        rf_txt = '（rf2o 无数据）'
        if r0 is not None and self.rf2o is not None:
            rdx = self.rf2o[0] - r0[0]
            rdy = self.rf2o[1] - r0[1]
            rby = -math.sin(r0[2]) * rdx + math.cos(r0[2]) * rdy
            rf_txt = '%.3f m（与底盘 odom 差 %.3f m）' % (sign * rby, abs(sign * rby - final))

        print("")
        print("=" * 56)
        print("  向%s横移结算" % label)
        print("  目标距离  : %.3f m" % a.dist)
        print("  实际位移  : %.3f m   纵向窜 %.3f m" % (final, bx))
        print("  误差      : %+.3f m" % (final - a.dist))
        print("  朝向变化  : %+.2f°" % dyaw)
        print("  用时      : %.1f s（平均 %.3f m/s）" % (elapsed, final / max(elapsed, 1e-3)))
        print("  底盘odom  : (%.3f, %.3f, %.1f°)" % (p1[0], p1[1], math.degrees(p1[2])))
        print("  rf2o 位移 : %s" % rf_txt)
        print("  motion_mode 序列: %s" % ' -> '.join(str(m) for _, m in self.modes))
        print("  结束原因  : %s" % ('到位' if ok else reason))
        print("=" * 56)

        if not ok:
            print("  注意: 未正常到位，原因：%s" % reason)

        return 0 if ok else 3


def main():
    ap = argparse.ArgumentParser(description='PARALLEL 定距横移')
    ap.add_argument('--dir', choices=['right', 'left'], default='right',
                    help='方向（默认 right）')
    ap.add_argument('--dist', type=float, default=1.0,
                    help='横移距离 m（默认 1.0）')
    ap.add_argument('--speed', type=float, default=0.20,
                    help='巡航横向速度 m/s（默认 0.20，上限 0.30）')
    ap.add_argument('--tol', type=float, default=0.02,
                    help='到位容差 m（默认 0.02）')
    ap.add_argument('--no-delay', action='store_true', help='跳过倒计时')
    ap.add_argument('--dry-run', action='store_true', help='只检查不动车')
    args = ap.parse_args()

    if args.dist <= 0 or args.dist > 5.0:
        ap.error("--dist 要在 (0, 5.0] 之间")
    if args.speed <= 0:
        ap.error("--speed 必须为正")

    rospy.init_node('side_move', anonymous=True)
    node = SideMover(args)
    try:
        return node.run()
    except KeyboardInterrupt:
        node.zero()
        print("\n中断，已停车。")
        return 0
    except Exception:
        node.zero()
        raise


if __name__ == '__main__':
    sys.exit(main() or 0)
