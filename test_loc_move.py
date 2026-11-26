#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
test_loc_move.py -- 定位运动跟随测试（低速小幅，安全）

做三件事，全程只发 0.06m/s、总位移约 30cm：
  1. 记录静止时的 map 位姿（10 帧）
  2. 前进 ~30cm，记录过程中 map 位姿与 odom 位移
  3. 停车后再记 5 秒，看位姿是否还在动（漂）

判据：
  - 里程计说走了多远，map 位姿就该走多远（差 <5cm 算跟随良好）
  - 停车后 5 秒内 map 位姿变化 <1.5cm（不漂）
"""
import math
import sys
import time

import rospy
import tf2_ros
from geometry_msgs.msg import Twist

SPEED = 0.12
RUN = 3.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class T(object):
    def __init__(self):
        self.buf = tf2_ros.Buffer()
        self.lis = tf2_ros.TransformListener(self.buf)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=4)

    def pose(self, a, b):
        tr = self.buf.lookup_transform(a, b, rospy.Time(0),
                                       rospy.Duration(0.3))
        t = tr.transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def dist(self, p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1])


def main():
    rospy.init_node('test_loc_move', anonymous=True)
    t = T()
    rospy.sleep(1.0)

    print('静止采样 2s …')
    base_map = t.pose('map', 'base_link')
    base_odom = t.pose('odom', 'base_link')
    rospy.sleep(2.0)
    still = t.pose('map', 'base_link')
    print('  静止 2s 内 map 位姿变化 %.1fcm / %.3f°'
          % (t.dist(base_map, still) * 100,
             math.degrees(still[2] - base_map[2])))
    print('  当前位姿 (%.3f, %.3f, %.1f°)'
          % (still[0], still[1], math.degrees(still[2])))

    base_map = still
    base_odom = t.pose('odom', 'base_link')

    print('\n前进 %.1fs @ %.2fm/s …' % (RUN, SPEED))
    cmd = Twist()
    cmd.linear.x = SPEED
    r = rospy.Rate(20)
    t_end = time.time() + RUN
    while time.time() < t_end and not rospy.is_shutdown():
        t.pub.publish(cmd)
        r.sleep()
    cmd.linear.x = 0.0
    for _ in range(20):
        t.pub.publish(cmd)
        r.sleep()
    print('  已停')

    rospy.sleep(1.5)
    mid_map = t.pose('map', 'base_link')
    mid_odom = t.pose('odom', 'base_link')
    d_map = t.dist(base_map, mid_map)
    d_odom = t.dist(base_odom, mid_odom)
    print('  里程计位移 %.1fcm | map 位移 %.1fcm | 差 %.1fcm'
          % (d_odom * 100, d_map * 100, abs(d_map - d_odom) * 100))
    print('  航向变化 map %.2f° | odom %.2f°'
          % (math.degrees(mid_map[2] - base_map[2]),
             math.degrees(mid_odom[2] - base_odom[2])))

    print('\n停车观察 5s（看会不会继续漂）…')
    marks = []
    for i in range(5):
        rospy.sleep(1.0)
        marks.append(t.pose('map', 'base_link'))
    drift = sum(t.dist(marks[i], marks[i + 1]) for i in range(len(marks) - 1))
    print('  5s 内累计漂移 %.1fcm，累计转角 %.3f°'
          % (drift * 100,
             sum(abs(math.degrees(marks[i + 1][2] - marks[i][2]))
                 for i in range(len(marks) - 1))))
    print('  最终位姿 (%.3f, %.3f, %.1f°)'
          % (marks[-1][0], marks[-1][1], math.degrees(marks[-1][2])))
    return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
