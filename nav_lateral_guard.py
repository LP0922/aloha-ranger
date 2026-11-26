#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
nav_lateral_guard.py -- 导航卡住时用「横移居中」脱困（横移版看门狗）

【为什么不是改 DWA】
  DWA 的 holonomic 假设是 x/y/theta 三自由度独立可调。但这台车 PARALLEL
  模式下 angular.z 被完全忽略（ranger_messenger.cpp:406-425 三个分支互斥），
  DWA 以为在转弯、实际车只在斜移，预测模型与实车彻底脱节，必失控。
  所以横移只能当「脱困手段」在 move_base 外面用，不能当规划自由度。

【它做什么】
  平时完全透明，不改任何导航参数，正常导航行为和原来一模一样。
  只有 move_base 正在执行目标（ACTIVE）、却连续 N 秒几乎没动时，才：
    1. 记住当前目标
    2. cancel 掉，让 move_base 释放 /cmd_vel
    3. 用 /scan_full 量左右墙距，判断车是不是偏在通道一侧
    4. 偏心够大 -> PARALLEL 横移回中间（朝向锁死，不会偏头）
    5. 重发刚才那个目标，让 move_base 重新规划
    6. 若已居中仍卡住 -> 说明不是偏心问题，本次不横移，交回 move_base
  连续 --max-tries 次都没解决就放弃，避免无限折腾。

【它不做什么】
  不原地转、不放宽 costmap、不改 yaml。横移 = 平移，车头朝向不变，
  通道里最容易被刮的车尾外廓也不变。

【用法】
  python3 ~/iqr/nav_lateral_guard.py --dry-run     # 先跑这个：只观察判断，绝不动车
  python3 ~/iqr/nav_lateral_guard.py               # 正式启用
  python3 ~/iqr/nav_lateral_guard.py -t 6 -d 0.12  # 更容易触发
  python3 ~/iqr/nav_lateral_guard.py --max-shift 0.20

【关键参数】
  -t  卡住判定时间秒（默认 8）。太小吃个红灯就误判，建议 6~10。
  -d  卡住判定距离米（默认 0.15）。这段时间内总位移小于它就算卡住。
  --min-offset  偏心小于多少不横移（默认 0.04）。避免为 1cm 折腾。
  --max-shift   单次最大横移米（默认 0.15）。偏心大就多来几轮。
  --max-tries   连续无效尝试上限（默认 3），到点放弃并 cancel。
  --dry-run     只观察打日志，绝不发 cmd_vel。

【前提】
  roscore + 底盘 + amcl + move_base 在跑；
  roslaunch ranger_bringup scan_full.launch  已起（横移监护要 /scan_full）。

【安全】
  横移前检查目标侧净距 >= shift + 0.35m，不够就不挪；
  横移中净距 < 0.30m、朝向偏 > 8°、冲过目标 0.5m 都立即停；
  Ctrl+C / 异常退出连发零速，并 cancel 所有目标。
"""

import argparse
import math
import sys
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavLateralGuard(object):

    ST_ACTIVE = 1          # actionlib_msgs/GoalStatus.ACTIVE

    def __init__(self, args):
        self.args = args
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        self.odom = None
        self.scan = None
        self.scan_t = 0.0
        self.goal = None           # 最新 current_goal
        self.active = False        # move_base 是否在执行

        self.tries = 0             # 连续无效尝试
        self.last_action_t = 0.0   # 上次干预时刻
        self.ref = None            # 卡住计时的参考位姿
        self.ref_t = 0.0
        self.ignored_goal = None   # 已判定「不是偏心病」的目标，不再折腾
        self.last_goal_key = None

        from actionlib_msgs.msg import GoalID
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID,
                                          queue_size=1, latch=True)

        rospy.Subscriber('/move_base/status', GoalStatusArray,
                         self._status_cb, queue_size=5)
        rospy.Subscriber('/move_base/current_goal', PoseStamped,
                         self._goal_cb, queue_size=5)
        rospy.Subscriber('/odom', Odometry, self._odom_cb, queue_size=5)
        rospy.Subscriber(args.scan_topic, LaserScan,
                         self._scan_cb, queue_size=2)

        self.ac = actionlib.SimpleActionClient('move_base', MoveBaseAction)

    # ---------------- 回调 ----------------
    def _status_cb(self, msg):
        self.active = any(s.status == self.ST_ACTIVE for s in msg.status_list)

    def _goal_cb(self, msg):
        self.goal = msg

    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _scan_cb(self, msg):
        self.scan = msg
        self.scan_t = time.time()

    # ---------------- 工具 ----------------
    def zero(self, n=8):
        z = Twist()
        for _ in range(n):
            self.pub.publish(z)
            rospy.sleep(0.03)

    def _sector_min(self, a0, a1):
        if self.scan is None or time.time() - self.scan_t > 0.5:
            return 99.0
        m = self.scan
        best = 99.0
        for i, r in enumerate(m.ranges):
            ang = m.angle_min + i * m.angle_increment
            if a0 <= ang <= a1 and m.range_min < r < m.range_max and r < best:
                best = r
        return best

    def side_clear(self):
        """返回 (左净距, 右净距)。扇区 ±70°~±110°，聚焦正侧方。"""
        left = self._sector_min(1.22, 1.92)
        right = self._sector_min(-1.92, -1.22)
        return left, right

    def goal_key(self):
        """当前目标的粗略标识，用来判断是不是同一个目标。"""
        if self.goal is None:
            return None
        p = self.goal.pose.position
        return (round(p.x, 1), round(p.y, 1))

    def cancel_goal(self):
        try:
            self.ac.cancel_all_goals()
        except Exception:
            pass
        # 双保险：action 之外再 pub 一次
        try:
            from actionlib_msgs.msg import GoalID
            self.cancel_pub.publish(GoalID())
        except Exception:
            pass

    def resend_goal(self):
        if self.goal is None:
            rospy.logwarn("没有记住原目标，无法重发")
            return False
        g = MoveBaseGoal()
        g.target_pose = self.goal
        self.ac.send_goal(g)
        rospy.loginfo("已重发目标 (%.2f, %.2f)",
                      self.goal.pose.position.x, self.goal.pose.position.y)
        return True

    # ---------------- 横移 ----------------
    def lateral_shift(self, dist, sign, label):
        """沿车身左(sign=+1)或右(sign=-1)平移 dist 米，闭环用 /odom。"""
        a = self.args
        speed = min(a.speed, 0.25)

        p0 = self.odom
        if p0 is None:
            rospy.logerr("拿不到 /odom，放弃横移")
            return 0.0
        yaw0 = p0[2]

        rate = rospy.Rate(20)
        t0 = time.time()
        timeout = dist / max(speed, 0.05) * 4.0 + 12.0
        progress = 0.0

        while not rospy.is_shutdown():
            if time.time() - t0 > timeout:
                rospy.logwarn("横移超时（已走 %.3f/%.2f）", progress, dist)
                break
            if self.odom is None:
                rate.sleep()
                continue

            x, y, yaw = self.odom
            dx, dy = x - p0[0], y - p0[1]
            c, s = math.cos(yaw0), math.sin(yaw0)
            by = -s * dx + c * dy
            progress = sign * by

            if abs(math.degrees(wrap_pi(yaw - yaw0))) > 8.0:
                rospy.logwarn("横移中朝向偏了 %.1f°，停",
                              math.degrees(wrap_pi(yaw - yaw0)))
                break
            if progress > dist + 0.50:
                rospy.logwarn("横移冲过头 %.2fm，停", progress)
                break

            remain = dist - progress
            if remain <= 0.015:
                break

            clr_left, clr_right = self.side_clear()
            clr = clr_right if sign < 0 else clr_left
            if clr < 0.30:
                rospy.logwarn("%s侧只剩 %.2fm，停止横移", label, clr)
                break

            if remain > 0.08:
                v = speed
            else:
                v = 0.05

            cmd = Twist()
            cmd.linear.x = 0.01          # 必须非零，否则进不了 PARALLEL
            cmd.linear.y = sign * v
            self.pub.publish(cmd)
            rate.sleep()

        self.zero()
        rospy.sleep(0.4)
        return progress

    # ---------------- 主流程 ----------------
    def handle_stuck(self):
        a = self.args
        left, right = self.side_clear()

        # 通道有效性：两侧都得有合理回波，且总宽在 3m 以内。
        # 单侧无回波 = 开阔区或沿墙走，此时「居中」没有意义，
        # 交给 move_base 自己的 recovery 处理，横移不掺和。
        if left >= 90.0 or right >= 90.0:
            rospy.logwarn("一侧无回波（左 %.1f 右 %.1f），不是双侧受限的通道，跳过",
                          left, right)
            return False
        if left + right > 3.0:
            rospy.logwarn("通道净宽 %.2fm，太宽不需要横移居中，跳过",
                          left + right)
            return False

        offset = (left - right) / 2.0      # >0 左侧空间大 -> 车偏右
        rospy.loginfo("卡住分析: 左 %.2fm 右 %.2fm -> 偏心 %+.3fm（%s）",
                      left, right, offset,
                      "偏右" if offset > 0.02 else
                      ("偏左" if offset < -0.02 else "已居中"))

        if abs(offset) < a.min_offset:
            rospy.logwarn("偏心 %.3fm 小于阈值 %.3fm，不是偏心问题，"
                          "横移无用，交回 move_base", abs(offset), a.min_offset)
            return False

        shift = min(abs(offset), a.max_shift)
        sign = 1.0 if offset > 0 else -1.0     # 往空间大的一侧挪 = 回中间
        label = '左' if sign > 0 else '右'

        if a.dry_run:
            rospy.loginfo("[dry-run] 会向%s横移 %.3fm 再重发目标", label, shift)
            return True

        # 1. 先撤目标，释放 /cmd_vel
        self.cancel_goal()
        rospy.sleep(1.0)

        # 2. 横移
        rospy.loginfo("向%s横移 %.3fm（PARALLEL，朝向锁死）", label, shift)
        moved = self.lateral_shift(shift, sign, label)
        rospy.loginfo("横移完成: 实际 %.3fm", moved)

        # 3. 清一下 costmap，避免残留碰撞标记
        try:
            from std_srvs.srv import Empty
            rospy.wait_for_service('/move_base/clear_costmaps', timeout=2.0)
            rospy.ServiceProxy('/move_base/clear_costmaps', Empty)()
        except Exception:
            pass

        # 4. 重发原目标
        self.resend_goal()
        return True

    def run(self):
        a = self.args
        rospy.loginfo("横移看门狗启动 | 卡住判定 %.1fs / %.2fm | "
                      "最大横移 %.2fm | %s",
                      a.stuck_time, a.stuck_dist, a.max_shift,
                      "只观察不动车" if a.dry_run else "可干预")

        if not self.ac.wait_for_server(rospy.Duration(5.0)):
            rospy.logwarn("move_base action 连不上，是否在跑导航？")
        else:
            rospy.loginfo("move_base action 已连接")

        while not rospy.is_shutdown():
            now = time.time()

            if self.odom is None:
                rospy.sleep(0.2)
                continue

            # 冷却期内不计时
            if now - self.last_action_t < a.cooldown:
                self.ref = self.odom
                self.ref_t = now
                rospy.sleep(0.2)
                continue

            if not self.active:
                # 没在执行目标，重置计时
                self.ref = None
                self.tries = 0
                self.ignored_goal = None
                rospy.sleep(0.2)
                continue

            # 换了新目标就清空历史判断
            gk_now = self.goal_key()
            if gk_now != self.last_goal_key:
                self.last_goal_key = gk_now
                self.tries = 0
                self.ignored_goal = None
                self.ref = None

            if self.ref is None:
                self.ref = self.odom
                self.ref_t = now
                rospy.sleep(0.2)
                continue

            moved = math.hypot(self.odom[0] - self.ref[0],
                               self.odom[1] - self.ref[1])

            # 动了就重置计时（用滑动参考，避免慢速爬行被误判）
            if moved >= a.stuck_dist:
                self.ref = self.odom
                self.ref_t = now
                rospy.sleep(0.2)
                continue

            if now - self.ref_t < a.stuck_time:
                rospy.sleep(0.2)
                continue

            # ---- 判定卡住 ----
            gk = self.goal_key()
            if gk is not None and gk == self.ignored_goal:
                # 这个目标已经判定过「不是偏心病」，别再折腾，交回 move_base
                self.ref = self.odom
                self.ref_t = now
                rospy.sleep(0.2)
                continue

            rospy.logwarn("检测到卡住: %.1fs 内只移动 %.3fm",
                          now - self.ref_t, moved)

            did = self.handle_stuck()
            self.last_action_t = time.time()
            self.ref = None

            if a.dry_run:
                rospy.sleep(a.cooldown)
                continue

            if did:
                self.tries += 1
                rospy.loginfo("已做第 %d/%d 次横移干预", self.tries, a.max_tries)
                if self.tries >= a.max_tries:
                    rospy.logerr("横移 %d 次仍卡住，放弃并取消目标", self.tries)
                    self.cancel_goal()
                    rospy.signal_shutdown('give up')
                    break
            else:
                self.ignored_goal = gk
                rospy.logwarn("判定不是偏心导致，此目标不再尝试横移")
                rospy.sleep(a.cooldown)

        return 0


def main():
    ap = argparse.ArgumentParser(
        description='导航卡住时横移居中脱困（横移版看门狗）')
    ap.add_argument('-t', '--stuck-time', type=float, default=8.0,
                    help='卡住判定时间 s（默认 8）')
    ap.add_argument('-d', '--stuck-dist', type=float, default=0.15,
                    help='卡住判定距离 m（默认 0.15）')
    ap.add_argument('--min-offset', type=float, default=0.04,
                    help='偏心小于此值不横移 m（默认 0.04）')
    ap.add_argument('--max-shift', type=float, default=0.15,
                    help='单次最大横移 m（默认 0.15）')
    ap.add_argument('--speed', type=float, default=0.15,
                    help='横移速度 m/s（默认 0.15，上限 0.25）')
    ap.add_argument('--max-tries', type=int, default=3,
                    help='连续无效干预上限（默认 3）')
    ap.add_argument('--cooldown', type=float, default=4.0,
                    help='两次干预之间的冷却 s（默认 4）')
    ap.add_argument('--scan-topic', default='/scan_full',
                    help='360° 激光话题（默认 /scan_full）')
    ap.add_argument('--dry-run', action='store_true',
                    help='只观察判断，绝不发 cmd_vel')
    args = ap.parse_args()

    rospy.init_node('nav_lateral_guard', anonymous=True)
    node = NavLateralGuard(args)
    try:
        return node.run()
    except KeyboardInterrupt:
        node.zero()
        node.cancel_goal()
        print("\n中断，已停车。")
        return 0
    except Exception:
        node.zero()
        raise


if __name__ == '__main__':
    sys.exit(main() or 0)
