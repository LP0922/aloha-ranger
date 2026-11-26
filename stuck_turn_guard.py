#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
stuck_turn_guard.py -- 导航卡住时自动原地掉头

【它做什么】
  平时完全不干预，前进优先，正常导航行为和原来一模一样。
  只有当 move_base 正在执行目标（状态 ACTIVE）、却连续 N 秒几乎没动
  （位移小于 D 米）——说明前方被静态障碍堵死、规划不出可行轨迹——
  才自动执行一次原地掉头：
    1. 取消当前目标（否则 move_base 会继续发 /cmd_vel 抢控制权）
    2. 暂时放开 costmap 碰撞约束（footprint 缩成点、膨胀归零、关静态层）
    3. 直接发角速度原地掉头
    4. 恢复 costmap 并清空
    5. 把刚才取消的目标重新发一遍，让 move_base 重新规划
  掉头后重新计时。连续掉头超过 --max-turns 次仍然卡住，就取消目标并放弃，
  避免在原地无限打转。

【用法】
  python3 ~/stuck_turn_guard.py                 # 默认：8 秒不动就掉头 180°
  python3 ~/stuck_turn_guard.py --dry-run       # 只观察打日志，绝不动车（建议先跑这个）
  python3 ~/stuck_turn_guard.py -t 5 -a 90      # 5 秒不动、每次转 90°
  python3 ~/stuck_turn_guard.py --max-turns 1   # 只允许自动掉头一次

【参数含义】
  -t  卡住判定时间：连续多少秒位移不足就算卡住。太小容易误判，
      正常导航中车被短暂挡住（比如等人走过）也会触发，建议 6~10 秒。
  -d  卡住判定距离：这段时间内总位移小于多少米。默认 0.15。
  -a  掉头角度：默认 180。转 90 只是改朝向，可能不解决问题。
  -w  角速度：默认 0.4 rad/s，底盘硬上限 0.7853。

【前提】
  roscore + ranger 底盘 + move_base 都在运行。建议先用 --dry-run 跑一段，
  看它判断"卡住"是否准确，再正式启用。

【安全】
  掉头期间会临时无视碰撞检测（和 turn_around.py 同样原理），车真的会转。
  请确认场地允许。Ctrl+C 会停车并恢复 costmap 参数。
"""

import argparse
import math
import os
import sys
import time
from collections import deque

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseActionGoal, MoveBaseGoal
from nav_msgs.msg import Odometry

# 复用掉头脚本里已经调好的组件，避免两套逻辑各自维护
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from turn_around import (CostmapRelaxer, MAX_OMEGA, wrap_pi,
                         yaw_from_quaternion)


class StuckTurnGuard(object):

    ST_ACTIVE = 1          # actionlib_msgs/GoalStatus.ACTIVE

    def __init__(self, args):
        self.angle = args.angle
        self.omega = args.omega
        self.stuck_time = args.stuck_time
        self.stuck_dist = args.stuck_dist
        self.max_turns = args.max_turns
        self.no_costmap = args.no_costmap
        self.dry_run = args.dry_run

        self.hist = deque()          # [(t, x, y)]，用于判断是否在原地
        self.current_yaw = None
        self.status = None
        self.got_status = False
        self.last_goal = None        # 记住目标，掉头后重发
        self.turns = 0               # 连续掉头次数
        self.cooldown_until = 0.0

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        rospy.Subscriber("/odom", Odometry, self._odom_cb)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self._status_cb)
        rospy.Subscriber("/move_base/goal", MoveBaseActionGoal, self._goal_cb)

        self.ac = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        self.relaxer = CostmapRelaxer()

    # ---------------- 回调 ----------------
    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        self.current_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        now = time.time()
        self.hist.append((now, p.x, p.y))
        # 只保留判定窗口稍长一点的历史
        while self.hist and now - self.hist[0][0] > self.stuck_time + 2.0:
            self.hist.popleft()

    def _status_cb(self, msg):
        self.got_status = True
        if msg.status_list:
            self.status = msg.status_list[-1].status
        else:
            self.status = None

    def _goal_cb(self, msg):
        self.last_goal = msg

    # ---------------- 判定 ----------------
    def _is_stuck(self):
        """最近 stuck_time 秒内位移是否小于 stuck_dist。"""
        now = time.time()
        if len(self.hist) < 10:
            return False

        window_start = now - self.stuck_time
        oldest = None
        for t, x, y in self.hist:
            if t >= window_start:
                oldest = (t, x, y)
                break
        if oldest is None:
            return False

        # 窗口必须真的攒满，否则刚启动时会误判
        if (now - oldest[0]) < self.stuck_time * 0.9:
            return False

        _, ox, oy = oldest
        _, cx, cy = self.hist[-1]
        moved = math.hypot(cx - ox, cy - oy)
        if moved < self.stuck_dist:
            rospy.logwarn_throttle(
                3.0, "疑似卡住: %.1f 秒内只移动了 %.3f m", now - oldest[0], moved)
            return True
        return False

    # ---------------- 动作 ----------------
    def _stop(self):
        zero = Twist()
        for _ in range(6):
            self.cmd_pub.publish(zero)
            time.sleep(0.03)

    def _spin(self):
        """原地旋转到目标角度，用 odom 的 yaw 增量闭环。"""
        target = math.radians(abs(self.angle))
        sign = -1.0 if self.angle < 0 else 1.0
        omega = min(abs(self.omega), MAX_OMEGA) * sign

        rate = rospy.Rate(20)
        cmd = Twist()
        cmd.angular.z = omega
        timeout = abs(target / omega) * 2.0 + 5.0
        t0 = time.time()

        last = self.current_yaw if self.current_yaw is not None else 0.0
        rotated = 0.0
        while not rospy.is_shutdown():
            if time.time() - t0 > timeout:
                rospy.logwarn("掉头超时，已转 %.1f°", math.degrees(rotated))
                break
            if self.current_yaw is None:
                rate.sleep()
                continue
            rotated += wrap_pi(self.current_yaw - last)
            last = self.current_yaw
            if abs(rotated) >= target:
                break
            self.cmd_pub.publish(cmd)
            rate.sleep()

        self._stop()
        rospy.loginfo("掉头完成，实际转过 %.1f°", math.degrees(rotated))

    def _handle_stuck(self):
        rospy.logwarn("判定卡死，准备原地掉头 %.0f°", self.angle)
        if self.dry_run:
            rospy.loginfo("[dry-run] 只记录判定，不动车")
            self.hist.clear()
            self.cooldown_until = time.time() + 5.0
            return

        goal = self.last_goal
        self.ac.cancel_all_goals()
        rospy.sleep(0.5)

        if not self.no_costmap:
            self.relaxer.relax()
            self.relaxer.clear()
        try:
            self._spin()
        finally:
            self._stop()
            if not self.no_costmap:
                self.relaxer.restore()
                self.relaxer.clear()

        if goal is not None:
            g = MoveBaseGoal()
            g.target_pose = goal.goal.target_pose
            self.ac.send_goal(g)
            rospy.loginfo("已重发原目标，交由 move_base 重新规划")
        else:
            rospy.logwarn("没记录到原目标，需手动在 rviz 里重新给点")

        self.hist.clear()
        self.cooldown_until = time.time() + 3.0

    # ---------------- 主循环 ----------------
    def run(self):
        rospy.loginfo("守护启动: 连续 %.1fs 位移 < %.2fm 即掉头 %.0f°，最多 %d 次",
                      self.stuck_time, self.stuck_dist, self.angle, self.max_turns)
        if self.dry_run:
            rospy.loginfo("当前为 dry-run 模式，只观察不动作")

        rate = rospy.Rate(10)
        t_start = time.time()
        while not rospy.is_shutdown():
            if not self.got_status and time.time() - t_start > 6.0:
                rospy.logwarn_throttle(15.0, "还没收到 /move_base/status，导航起来了吗？")

            if time.time() < self.cooldown_until:
                rate.sleep()
                continue

            if self.status == self.ST_ACTIVE and self._is_stuck():
                if self.turns >= self.max_turns:
                    rospy.logerr("已连续掉头 %d 次仍然走不出去，放弃当前目标。"
                                 "（如需继续，重新在 rviz 给点）", self.turns)
                    if not self.dry_run:
                        self.ac.cancel_all_goals()
                    self.turns = 0
                    self.hist.clear()
                    self.cooldown_until = time.time() + 10.0
                else:
                    self._handle_stuck()
                    self.turns += 1
            elif self.status != self.ST_ACTIVE:
                # 目标完成/取消/失败时，重置计数，为下一次任务做准备
                if self.turns:
                    self.turns = 0

            rate.sleep()


def main():
    ap = argparse.ArgumentParser(
        description="导航卡住时自动原地掉头（前进优先，只在卡死时介入）")
    ap.add_argument("-t", "--stuck-time", type=float, default=8.0,
                    help="连续多少秒几乎不动判为卡住（默认 8）")
    ap.add_argument("-d", "--stuck-dist", type=float, default=0.15,
                    help="这段时间内位移小于多少米（默认 0.15）")
    ap.add_argument("-a", "--angle", type=float, default=180.0,
                    help="掉头角度，度（默认 180）")
    ap.add_argument("-w", "--omega", type=float, default=0.4,
                    help="角速度 rad/s（默认 0.4，上限 %.2f）" % MAX_OMEGA)
    ap.add_argument("--max-turns", type=int, default=3,
                    help="连续掉头上限，超过就放弃目标（默认 3）")
    ap.add_argument("--no-costmap", action="store_true",
                    help="不动 costmap 参数，只发速度指令")
    ap.add_argument("--dry-run", action="store_true",
                    help="只观察和打印判定结果，不动车")
    args = ap.parse_args()

    rospy.init_node("stuck_turn_guard", anonymous=True)

    guard = StuckTurnGuard(args)
    if not guard.ac.wait_for_server(rospy.Duration(5.0)):
        rospy.logwarn("5 秒内没连上 /move_base，若导航还没启动请先启动它")

    try:
        guard.run()
    except KeyboardInterrupt:
        pass
    finally:
        guard._stop()
        rospy.loginfo("已退出，车辆停车。")


if __name__ == "__main__":
    main()
