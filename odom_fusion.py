#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
odom_fusion.py -- 底盘轮速里程计 + 激光里程计 融合，供 AMCL / move_base 使用

【为什么要融合】
  /odom_rf2o  (rf2o, 10Hz)  激光 scan-to-scan 匹配
      + 看的是真实环境，长期不漂
      - 前后帧点云重叠少时选点跳变，单帧能跳 10~30cm；旋转时最差

  /ranger_base_node/odom (50Hz)  编码器 + 舵角积分
      + 平滑、50Hz、永不突跳，move_base 控制环用着顺
      - 打滑就废（轮子空转照样记数），且一路累积

  两者误差特性正好互补：位置长期靠 rf2o，短时平滑靠底盘。

【核心：怎么区分"跳变"和"真漂移"】
  两种情况的残差都大，但形状不同：
      跳变  残差一帧内从 0 蹦到 20cm，一两帧后又回来  -> 残差突变
      漂移  残差慢慢长起来，而且一直在那儿            -> 残差缓变
  所以判据放在残差的"帧间变化量"上，不是残差本身的大小：
      |e_k - e_{k-1}| > --jump-gate  ->  判定跳变，这一帧不修
      否则                          ->  按增益正常修
  连续丢 --max-skip 帧还不回来，说明是真的变了（rf2o 重启/重定位），
  就强制接受，避免融合和现实彻底脱节。

  试过"残差持续大就放大增益"那一版，方向是错的：打滑造成的残差是持续
  的大值，会先把增益顶满，之后的跳变就全吃进去了。离线仿真里那版最大
  误差 56cm，比固定增益的 26cm 还差。记录在此，别再绕回去。

【坐标系】
  融合位姿住在 rf2o 的 odom 系里（AMCL 的 map->odom 修正的就是这个系）。
  底盘 odom 与它原点不同、yaw 偏置也不同，所以只取它的**增量**，投影到
  车体系再用 —— 增量与原点无关，偏置自动消掉。

【和原有链路的关系】
  rf2o 要让出 /odom 和 TF：
      roslaunch ranger_bringup open_lidar.launch \\
          rf2o_odom_topic:=/odom_rf2o rf2o_publish_tf:=false
  本节点发 /odom 和唯一的 odom->base_link TF。
  AMCL / move_base / retrace 都不用改，照常订阅 /odom。

用法:
  python3 ~/iqr/odom_fusion.py
  python3 ~/iqr/odom_fusion.py --k-pos 0.4 --jump-gate 0.06
  python3 ~/iqr/odom_fusion.py --dry-run     # 只统计，不发 TF 和 /odom
"""

import argparse
import math
import sys
import time

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_of(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def clamp_vec(ex, ey, lim):
    """向量限幅：按合成长度等比缩。

    分量各自截的话，斜着跳 45° 能放过 √2 倍的量，实车就是"限幅 20cm
    却蹦了 28cm"。
    """
    n = math.hypot(ex, ey)
    if n <= lim or n < 1e-9:
        return ex, ey
    s = lim / n
    return ex * s, ey * s


class OdomFusion(object):

    def __init__(self, args):
        self.args = args

        self.base = None          # 底盘 odom 最新位姿 (x, y, yaw)
        self.base_t = 0.0
        self.base_prev = None     # 底盘上一帧，算增量用
        self.rf2o = None          # rf2o 最新观测
        self.rf2o_t = 0.0
        self.rf2o_new = False

        self.fused = None         # 融合位姿，rf2o 的 odom 系
        self.e_prev = (0.0, 0.0)  # 上一帧位置残差，跳变门用
        self.skip = 0             # 连续丢了几个 rf2o 帧
        self.still = 0.0          # 底盘连续静止了多久，ZUPT 用
        self.twist = (0.0, 0.0, 0.0)   # 车体系 vx, vy, wz，透传底盘

        # 统计
        self.st = {'n_pred': 0, 'n_corr': 0, 'n_skip': 0, 'n_jump': 0,
                   'n_zupt': 0, 'e_max': 0.0, 't0': time.time()}
        self.last_log = 0.0

        self.pub = rospy.Publisher(args.out_topic, Odometry, queue_size=10)
        self.tf = tf2_ros.TransformBroadcaster() if args.publish_tf else None

        rospy.Subscriber(args.rf2o_topic, Odometry, self._rf2o_cb, queue_size=5)
        rospy.Subscriber(args.base_topic, Odometry, self._base_cb, queue_size=20)

        rospy.Timer(rospy.Duration(1.0 / max(args.rate, 1.0)), self._tick)

    # ---------------- 回调 ----------------
    def _rf2o_cb(self, msg):
        p = msg.pose.pose
        self.rf2o = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.rf2o_t = time.time()
        self.rf2o_new = True

    def _base_cb(self, msg):
        p = msg.pose.pose
        cur = (p.position.x, p.position.y, yaw_of(p.orientation))

        now = time.time()
        dt = min(max(now - self.base_t, 1e-3), 0.2) if self.base_t else 0.02
        self.base = cur
        self.base_t = now

        t = msg.twist.twist
        self.twist = (t.linear.x, t.linear.y, t.angular.z)

        if self.base_prev is None:
            self.base_prev = cur
            return

        # 底盘增量：投影到"上一帧车体系"
        dxw = cur[0] - self.base_prev[0]
        dyw = cur[1] - self.base_prev[1]
        c, s = math.cos(self.base_prev[2]), math.sin(self.base_prev[2])
        dxb = c * dxw + s * dyw
        dyb = -s * dxw + c * dyw
        dyaw = wrap_pi(cur[2] - self.base_prev[2])
        self.base_prev = cur

        # 零速检测（ZUPT）。
        # 实测底盘 odom 静止 30 秒漂移 0.0cm/0.0°，编码器非常干净；
        # 而同一时间 rf2o 能漂 15cm、7°。所以"底盘说没动"是可信的：
        # 车真静止时，rf2o 的任何位移都是它自己在漂，不能跟着走。
        if math.hypot(dxb, dyb) + abs(dyaw) < 1e-4:
            self.still += dt
        else:
            if self.still > self.args.zupt_time:
                rospy.loginfo("恢复运动（静止了 %.1fs，期间 rf2o 的漂移没有跟）",
                              self.still)
            self.still = 0.0

        if self.fused is None:
            # 等第一帧 rf2o 定原点；这期间不发位姿，免得凭空从 (0,0) 起
            return

        # 把车体系增量应用到融合位姿（预测）
        cf, sf = math.cos(self.fused[2]), math.sin(self.fused[2])
        self.fused = (self.fused[0] + cf * dxb - sf * dyb,
                      self.fused[1] + sf * dxb + cf * dyb,
                      wrap_pi(self.fused[2] + dyaw))
        self.st['n_pred'] += 1

        self._correct()

    # ---------------- 修正 ----------------
    def _correct(self):
        if not self.rf2o_new or self.rf2o is None or self.fused is None:
            return
        self.rf2o_new = False

        a = self.args

        # ZUPT：车确实没动的时候，rf2o 报的位移全是它自己在漂，一律不跟。
        # e_prev 也刻意不更新 —— 保持静止前的残差，这样解除静止后那一大截
        # 偏差会被跳变门识别成"突变"，先丢几帧再慢慢修，不会一下子拽过去。
        if self.still >= a.zupt_time:
            self.st['n_zupt'] += 1
            return

        ex = self.rf2o[0] - self.fused[0]
        ey = self.rf2o[1] - self.fused[1]
        eyaw = wrap_pi(self.rf2o[2] - self.fused[2])

        e_pos = math.hypot(ex, ey)
        if e_pos > self.st['e_max']:
            self.st['e_max'] = e_pos

        # 跳变门：看残差这一帧变了多少
        de = math.hypot(ex - self.e_prev[0], ey - self.e_prev[1])
        if de > a.jump_gate:
            self.skip += 1
            if self.skip < a.max_skip:
                # 判定跳变，这一帧不修，让底盘预测顶着
                self.e_prev = (ex, ey)
                self.st['n_skip'] += 1
                if self.skip == 1:
                    self.st['n_jump'] += 1
                    rospy.logwarn_throttle(
                        2.0, "rf2o 疑似跳变 %.0fcm，先不跟，用底盘预测顶着"
                             "（连续 %d 帧才认）", de * 100, a.max_skip)
                return
            rospy.logwarn("rf2o 连续 %d 帧偏离，判定为真实变化，强制接受"
                          "（偏差 %.0fcm）", self.skip, e_pos * 100)
        else:
            self.skip = 0

        self.e_prev = (ex, ey)

        ex, ey = clamp_vec(ex, ey, a.corr_max)
        yl = math.radians(a.corr_max_yaw)
        eyaw = max(-yl, min(yl, eyaw))

        self.fused = (self.fused[0] + a.k_pos * ex,
                      self.fused[1] + a.k_pos * ey,
                      wrap_pi(self.fused[2] + a.k_yaw * eyaw))
        self.st['n_corr'] += 1

    # ---------------- 发布 ----------------
    def _tick(self, _evt):
        if self.fused is None:
            # 还没有 rf2o：把观测当位姿，至少让 TF 通
            if self.rf2o is not None:
                self.fused = self.rf2o
                rospy.loginfo("融合位姿初始化为 rf2o 当前值 (%.2f, %.2f, %.0f°)",
                              self.fused[0], self.fused[1],
                              math.degrees(self.fused[2]))
            else:
                return

        if not self.args.dry_run:
            self._publish_odom()

        now = time.time()
        if now - self.last_log > 5.0 and not self.args.quiet:
            self._report()
            self.last_log = now

    def _publish_odom(self):
        stamp = rospy.Time.now()
        x, y, yaw = self.fused

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.args.odom_frame
        od.child_frame_id = self.args.base_frame
        od.pose.pose.position.x = x
        od.pose.pose.position.y = y
        qx, qy, qz, qw = quat_of(yaw)
        od.pose.pose.orientation.x = qx
        od.pose.pose.orientation.y = qy
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw
        # 协方差给个像样的值，move_base 会用它判断该不该信
        od.pose.covariance[0] = 0.02 ** 2
        od.pose.covariance[7] = 0.02 ** 2
        od.pose.covariance[35] = 0.01 ** 2
        vx, vy, wz = self.twist
        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = vy
        od.twist.twist.angular.z = wz
        od.twist.covariance[0] = 0.05 ** 2
        od.twist.covariance[7] = 0.05 ** 2
        od.twist.covariance[35] = 0.10 ** 2
        self.pub.publish(od)

        if self.tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.args.odom_frame
            t.child_frame_id = self.args.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)

    def _report(self):
        dt = max(time.time() - self.st['t0'], 1e-3)
        rf_age = time.time() - self.rf2o_t if self.rf2o_t else 99.0
        bs_age = time.time() - self.base_t if self.base_t else 99.0
        rospy.loginfo(
            "融合中 | 位姿 (%.2f, %.2f, %.0f°) | 预测 %d 修正 %d "
            "跳过 %d 静止冻结 %d | 最大残差 %.0fcm | "
            "rf2o %.1fs前 底盘 %.1fs前 | %.0fHz",
            self.fused[0], self.fused[1], math.degrees(self.fused[2]),
            self.st['n_pred'], self.st['n_corr'], self.st['n_skip'],
            self.st['n_zupt'], self.st['e_max'] * 100, rf_age, bs_age,
            self.st['n_pred'] / dt)
        if rf_age > 2.0:
            rospy.logwarn("rf2o 已经 %.1fs 没数据，正在纯底盘推算（会漂）", rf_age)
        if bs_age > 2.0:
            rospy.logwarn("底盘 odom 已经 %.1fs 没数据，位姿不再推进", bs_age)


def main():
    ap = argparse.ArgumentParser(description='底盘轮速 + 激光里程计融合')
    ap.add_argument('--rf2o-topic', default='/odom_rf2o',
                    help='rf2o 输出话题（注意：和本节点输出的 /odom 不能是同一个）')
    ap.add_argument('--base-topic', default='/ranger_base_node/odom',
                    help='底盘里程计话题')
    ap.add_argument('--out-topic', default='/odom', help='融合结果话题')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--rate', type=float, default=50.0, help='TF 发布频率')
    ap.add_argument('--k-pos', type=float, default=0.30,
                    help='位置修正增益（默认 0.30，离线仿真最优）')
    ap.add_argument('--k-yaw', type=float, default=0.50,
                    help='航向修正增益（默认 0.50）')
    ap.add_argument('--jump-gate', type=float, default=0.05,
                    help='残差帧间变化超过这个量就判定跳变、这一帧不修 m'
                         '（默认 0.05）')
    ap.add_argument('--max-skip', type=int, default=10,
                    help='连续丢弃多少帧后强制接受（默认 10，10Hz 下是 1 秒）')
    ap.add_argument('--zupt-time', type=float, default=0.5,
                    help='底盘连续静止超过这么久，就冻结位姿、不跟 rf2o 的漂移 s'
                         '（默认 0.5）。实测底盘静止 30s 零漂，rf2o 能漂 15cm，'
                         '所以"底盘说没动"比"激光说动了"可信')
    ap.add_argument('--corr-max', type=float, default=0.20,
                    help='单帧最大位置修正量（向量限幅）m（默认 0.20）')
    ap.add_argument('--corr-max-yaw', type=float, default=8.0,
                    help='单帧最大航向修正 度（默认 8）')
    ap.add_argument('--no-tf', dest='publish_tf', action='store_false',
                    help='不发布 odom->base_link TF')
    ap.add_argument('--dry-run', action='store_true',
                    help='只统计不发 TF 和 /odom，用来先看数据质量')
    ap.add_argument('--quiet', action='store_true', help='关掉周期日志')
    args = ap.parse_args()

    if args.rf2o_topic == args.out_topic:
        ap.error("--rf2o-topic 和 --out-topic 不能相同（会自己订阅自己）。"
                 "先把 rf2o 的 odom_topic 改成 /odom_rf2o")
    if not (0.0 < args.k_pos <= 1.0) or not (0.0 < args.k_yaw <= 1.0):
        ap.error("--k-pos / --k-yaw 要在 (0, 1] 之间")
    if args.max_skip < 1:
        ap.error("--max-skip 至少为 1")

    rospy.init_node('odom_fusion', anonymous=False)
    node = OdomFusion(args)
    rospy.loginfo("odom_fusion 启动 | %s + %s -> %s | k=%.2f/%.2f "
                  "门限 %.0fcm 限幅 %.0fcm%s",
                  args.rf2o_topic, args.base_topic, args.out_topic,
                  args.k_pos, args.k_yaw, args.jump_gate * 100,
                  args.corr_max * 100, ' [dry-run]' if args.dry_run else '')
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
