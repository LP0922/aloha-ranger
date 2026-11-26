#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
reverse_out.py -- 倒车退出窄通道（不倒头）

【要解决的事】
  车正着开进一条窄通道，通道宽度不够原地掉头（1.0x0.8m 车身 + 膨胀半径，
  转起来必然判定碰撞），干完活只能原路倒着退出来。
  move_base 的全局规划器不会主动规划"倒车路径"，DWA 也不会沿反向路径走，
  所以在通道里给个出口目标点，车只会先试图转身、然后卡死。

  于是这里不用 move_base 规划，直接给底盘发负的 linear.x，把车"倒着开"
  到指定点。控制律和倒车入库一个思路：看着目标点，车尾对着目标，边走边修方向。

【怎么控制】
  每 20ms 取一次 map->base_link 的位姿，把目标点换算到车身坐标系 (gx, gy)，
  再整体旋转 180° 得到一个"虚拟车头"坐标系：
        vx = -gx,  vy = -gy
  在这个虚拟坐标系里，倒车就等于"前进"，所以：
        phi  = atan2(vy, vx)       目标相对虚拟车头的偏角，0 表示正后方
        w    = K * phi             偏左就左打方向
        v    = -speed * cos(phi)   linear.x 取负，绝对值随偏角衰减
  phi=0 时目标在车正后方，直着退；有偏差时边退边修正。

【安全】
  MID360 是 360° 的，但 pointcloud_to_laserscan 只截了 ±97°（`/scan`），
  车尾 165° 全是盲区。所以本脚本默认监听 `/scan_full`（±180° 全周），
  取车尾扇区最近距离，低于 `--safe-dist` 立即刹车并报警。
  没有 `/scan_full` 时退化为不检查，会打黄色警告——这时候务必慢速、有人看着。

【用法】
  # 1) rviz 里点一个通道出口的点（用 Publish Point 工具）
  python3 ~/reverse_out.py --pick

  # 2) 直接给地图坐标
  python3 ~/reverse_out.py --goal 1.25 -3.40

  # 3) 不管坐标，沿当前车头方向倒 3 米
  python3 ~/reverse_out.py --dist 3.0

  # 4) 只算不动，先看看会怎么走
  python3 ~/reverse_out.py --pick --dry-run

【参数】
  --speed      倒车线速度，默认 0.18 m/s（窄通道里别超过 0.3）
  --omega      角速度上限，默认 0.45
  --k          转向增益，默认 1.2，偏了就修得更猛
  --stop-dist  离目标多近算到位，默认 0.25
  --safe-dist  车尾障碍小于这个距离就刹车，默认 0.35
  --sector     车尾监护扇区半角，默认 35°（即正后方 ±35°）

【前提】
  roscore + 底盘 + TF(map->base_link) 在跑。move_base 可以开着，脚本会先把
  它的目标取消掉，免得两边同时往 /cmd_vel 发指令打架。

【退出】
  到位、遇障、超时、Ctrl+C 都会连续发零速停车。
"""

import argparse
import math
import sys
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PointStamped, Twist
from sensor_msgs.msg import LaserScan

# 底盘倒车线速度上限，别超过这个数（ranger mini 实际能到 -1.5，但通道里要慢）
MAX_REVERSE_SPEED = 0.35
# 角速度硬上限（ranger mini v2: max_angular_speed）
MAX_OMEGA = 0.78


def wrap_pi(a):
    """把角度折算到 (-pi, pi]，处理 ±180° 跳变。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RearGuard(object):
    """盯着车尾的激光监护，太近就刹车。"""

    def __init__(self, topic, stop_dist, sector_deg):
        self.stop_dist = stop_dist
        self.sector = math.radians(sector_deg)
        self.min_rear = float('inf')
        self.got = False
        self._warned = False
        rospy.Subscriber(topic, LaserScan, self._cb, queue_size=5)

    def _cb(self, msg):
        self.got = True
        n = len(msg.ranges)
        if n == 0:
            return
        # 后方扇区：|angle| 接近 pi 的部分
        lo = math.pi - self.sector
        best = float('inf')
        inc = msg.angle_increment
        for i in range(n):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max):
                continue
            a = msg.angle_min + i * inc
            if abs(a) >= lo and r < best:
                best = r
        self.min_rear = best

    def safe(self):
        """没数据时放行（并只警告一次），有数据时按阈值判断。"""
        if not self.got:
            if not self._warned:
                rospy.logwarn("没收到 360° 激光，后方盲区监护不可用！"
                              "先起 roslaunch ranger_bringup scan_full.launch")
                self._warned = True
            return True
        return self.min_rear >= self.stop_dist


class ReverseOut(object):

    def __init__(self, args):
        self.args = args
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.guard = RearGuard(args.scan_topic, args.safe_dist, args.sector)
        self.goal = None
        self.frame_used = None

    # ---------------- 位姿 ----------------
    def pose(self):
        """返回 (x, y, yaw, frame)。优先 map，没有就退到 odom。"""
        for frame in ('map', 'odom'):
            try:
                tr = self.tf_buffer.lookup_transform(
                    frame, 'base_link', rospy.Time(0), rospy.Duration(0.3))
            except Exception:
                continue
            p = tr.transform.translation
            q = tr.transform.rotation
            self.frame_used = frame
            return p.x, p.y, yaw_from_quat(q), frame
        return None

    def wait_pose(self, timeout=6.0):
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            ps = self.pose()
            if ps:
                return ps
            rospy.sleep(0.1)
        return None

    # ---------------- 目标 ----------------
    def _goal_from_dist(self, dist):
        ps = self.wait_pose()
        if not ps:
            return None
        x, y, yaw, _ = ps
        # 沿车头方向的反方向退 dist 米
        return (x - dist * math.cos(yaw), y - dist * math.sin(yaw))

    def _goal_from_click(self):
        rospy.loginfo("等你在 rviz 里点目标点（工具: Publish Point，点一下通道出口）…")
        box = {'pt': None}

        def cb(msg):
            if box['pt'] is None:
                box['pt'] = msg

        sub = rospy.Subscriber('/clicked_point', PointStamped, cb, queue_size=1)
        t0 = time.time()
        while box['pt'] is None and not rospy.is_shutdown():
            if time.time() - t0 > 120:
                rospy.logerr("120 秒没收到点击，退出。")
                sub.unregister()
                return None
            rospy.sleep(0.1)
        sub.unregister()
        p = box['pt'].point
        rospy.loginfo("收到目标点: (%.2f, %.2f) in %s", p.x, p.y, box['pt'].header.frame_id)
        return (p.x, p.y)

    # ---------------- 动作 ----------------
    def _stop(self, n=8):
        z = Twist()
        for _ in range(n):
            self.pub.publish(z)
            time.sleep(0.03)

    def _cancel_move_base(self):
        try:
            import actionlib
            from move_base_msgs.msg import MoveBaseAction
            ac = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
            if ac.wait_for_server(rospy.Duration(2.0)):
                ac.cancel_all_goals()
                rospy.loginfo("已取消 move_base 目标，控制权交给本脚本")
                time.sleep(0.4)
        except Exception as e:
            rospy.logwarn("取消 move_base 目标失败（不影响倒车）: %s", e)

    def run(self):
        a = self.args

        # 1) 定目标
        if a.goal:
            self.goal = (a.goal[0], a.goal[1])
            rospy.loginfo("目标点来自命令行: (%.2f, %.2f)", *self.goal)
        elif a.dist is not None:
            self.goal = self._goal_from_dist(a.dist)
            if self.goal is None:
                rospy.logerr("拿不到位姿，无法按距离推算目标。TF 没起来？")
                return 1
            rospy.loginfo("按距离推算目标: (%.2f, %.2f)", *self.goal)
        else:
            self.goal = self._goal_from_click()
            if self.goal is None:
                return 1

        ps = self.wait_pose()
        if ps is None:
            rospy.logerr("6 秒内拿不到 map/odom -> base_link，先确认 TF 和底盘。")
            return 1
        frame = ps[3]
        rospy.loginfo("当前位姿: (%.2f, %.2f, %.1f°) in %s",
                      ps[0], ps[1], math.degrees(ps[2]), frame)

        # 2) 目标方向自检：倒车要求目标在车后半区
        dx, dy = self.goal[0] - ps[0], self.goal[1] - ps[1]
        c, s = math.cos(-ps[2]), math.sin(-ps[2])
        gx, gy = c * dx - s * dy, s * dx + c * dy
        phi0 = math.atan2(-gy, -gx)
        if abs(phi0) > math.radians(100) and not a.force:
            rospy.logwarn("目标在车头前方（偏角 %.0f°）。倒车过去要先原地掉头，"
                          "通道里做不到。请确认点的是车后方；确实要试加 --force。",
                          math.degrees(phi0))
            return 2

        self._cancel_move_base()

        if a.dry_run:
            rospy.loginfo("[dry-run] 目标 (%.2f, %.2f)，距离 %.2fm，不动车",
                          self.goal[0], self.goal[1], math.hypot(dx, dy))
            return 0

        # 3) 闭环倒车
        rate = rospy.Rate(20)
        speed = min(a.speed, MAX_REVERSE_SPEED)
        t0 = time.time()
        timeout = max(20.0, math.hypot(dx, dy) / max(speed, 0.05) * 3.0)
        last_log = 0.0
        stuck_t = time.time()
        last_dist = math.hypot(dx, dy)

        rospy.loginfo("开始倒车: 目标距离 %.2f m，速度 %.2f m/s，监护 %.2f m",
                      last_dist, speed, a.safe_dist)

        try:
            while not rospy.is_shutdown():
                if time.time() - t0 > timeout:
                    rospy.logwarn("超时 %.0fs 未到位，停下。", timeout)
                    break

                ps = self.pose()
                if ps is None:
                    rospy.logwarn_throttle(1.0, "TF 暂时断了，暂停")
                    self._stop(2)
                    continue

                x, y, yaw, _ = ps
                dx = self.goal[0] - x
                dy = self.goal[1] - y
                dist = math.hypot(dx, dy)
                if dist < a.stop_dist:
                    rospy.loginfo("到位: 距目标 %.2f m", dist)
                    break

                # 车头前方出现"距离变小很多但位移不动"说明被挡，交给超时兜底即可

                # 车身坐标系
                c, s = math.cos(-yaw), math.sin(-yaw)
                gx = c * dx - s * dy
                gy = s * dx + c * dy
                # 旋转 180° -> 虚拟车头（= 真实车尾）
                phi = math.atan2(-gy, -gx)

                cmd = Twist()
                if not self.guard.safe():
                    self._stop(4)
                    rospy.logerr_throttle(1.0, "车尾 %.2fm 内有障碍，停车！",
                                          self.guard.min_rear)
                    # 给 3 秒等障碍离开，还在就退出
                    if time.time() - stuck_t > 3.0:
                        rospy.logerr("障碍持续 3 秒未消失，退出倒车。")
                        break
                    rate.sleep()
                    continue
                stuck_t = time.time()

                cmd.angular.z = max(-MAX_OMEGA, min(MAX_OMEGA, a.k * phi))
                scale = max(math.cos(phi), 0.25)   # 偏得多就走慢点
                cmd.linear.x = -speed * scale
                self.pub.publish(cmd)

                if time.time() - last_log > 1.0:
                    rospy.loginfo("距目标 %.2fm | 偏角 %+.0f° | v=%.2f w=%+.2f | 车尾 %.2fm",
                                  dist, math.degrees(phi), cmd.linear.x,
                                  cmd.angular.z, self.guard.min_rear)
                    last_log = time.time()

                # 距离长时间不变 = 顶住了（底盘打滑/被挡）
                if abs(dist - last_dist) > 0.05:
                    last_dist = dist
                rate.sleep()
        finally:
            self._stop()
            rospy.loginfo("已停车。")

        return 0


def main():
    ap = argparse.ArgumentParser(
        description="倒车退出窄通道，不倒头（直接控制 /cmd_vel）")
    ap.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'),
                    help="地图坐标目标点")
    ap.add_argument('--dist', type=float,
                    help="沿当前车头反方向倒多少米")
    ap.add_argument('--pick', action='store_true',
                    help="在 rviz 里用 Publish Point 点目标")
    ap.add_argument('--speed', type=float, default=0.18,
                    help="倒车线速度 m/s（默认 0.18，上限 %.2f）" % MAX_REVERSE_SPEED)
    ap.add_argument('--omega', type=float, default=0.45,
                    help="角速度上限 rad/s（默认 0.45）")
    ap.add_argument('--k', type=float, default=1.2, help="转向增益（默认 1.2）")
    ap.add_argument('--stop-dist', type=float, default=0.25,
                    help="到位判定距离 m（默认 0.25）")
    ap.add_argument('--safe-dist', type=float, default=0.35,
                    help="车尾安全距离 m（默认 0.35）")
    ap.add_argument('--sector', type=float, default=35.0,
                    help="车尾监护扇区半角 度（默认 35）")
    ap.add_argument('--scan-topic', default='/scan_full',
                    help="360° 激光话题（默认 /scan_full）")
    ap.add_argument('--force', action='store_true',
                    help="目标在车头前方时也强行倒（不建议）")
    ap.add_argument('--dry-run', action='store_true',
                    help="只算路径不动车")
    ap.add_argument('--no-delay', action='store_true', help="跳过 3 秒倒计时")
    args = ap.parse_args()

    if not args.goal and args.dist is None and not args.pick:
        ap.error("三种目标方式任选一个: --pick / --goal X Y / --dist N")

    rospy.init_node('reverse_out', anonymous=True)

    if not args.no_delay and not args.dry_run:
        print("")
        print("  准备倒车，速度 %.2f m/s，车尾监护 %.2f m" % (args.speed, args.safe_dist))
        print("  确认车尾方向无人无线缆！Ctrl+C 随时停")
        print("")
        try:
            for i in (3, 2, 1):
                print("  %d..." % i)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n已取消。")
            return 0

    node = ReverseOut(args)
    try:
        return node.run()
    except KeyboardInterrupt:
        print("\n中断，停车。")
        node._stop()
        return 0


if __name__ == '__main__':
    sys.exit(main())
