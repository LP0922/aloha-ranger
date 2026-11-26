#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scan_median_filter.py — 激光扫描多帧中值滤波

背景
----
MID360 是非重复扫描雷达，一帧点云在角度上分布不均。经 pointcloud_to_laserscan
压成 2D 扫描后，每个角度 bin 平均只有 3~4 个点，而该节点每个 bin 只取"最近点"。
相邻两帧里这几个点完全换了位置，于是同一个 bin 的距离忽近忽远 ——
实测帧间 RMS 差异约 1.5 米，p99 超过 6 米。

rf2o_laser_odometry 在这种数据上做 scan-to-scan 配准，会把噪声解释成运动，
静止时也输出 0.087 m/s 的假速度，于是定位持续漂移、偶发跳变。

做法
----
维护最近 N 帧扫描，逐 bin 取中值。静态场景中真实的墙面/障碍在每帧都出现且距离
接近，中值会保留它；而随机跳变的离群点会被中值吃掉。

副作用：引入 (N-1)/2 帧的延迟。10Hz + N=5 时约 0.2 秒，对低速导航无影响。

用法
----
    rosrun 或直接:  python3 scan_median_filter.py
    python3 scan_median_filter.py _window:=7 _out:=/scan_filtered

参数
----
    ~window   中值窗口帧数，默认 5，必须为奇数（偶数会自动 +1）
    ~out      输出话题，默认 /scan_filtered
    ~in       输入话题，默认 /scan
"""

import numpy as np
import rospy
from collections import deque
from sensor_msgs.msg import LaserScan


class ScanMedianFilter(object):
    def __init__(self):
        win = int(rospy.get_param('~window', 5))
        if win < 1:
            win = 1
        if win % 2 == 0:
            win += 1
        self.window = win
        self.in_topic = rospy.get_param('~in', '/scan')
        self.out_topic = rospy.get_param('~out', '/scan_filtered')

        self.buf = deque(maxlen=win)
        self.nbins = None
        self.frames_in = 0
        self.frames_out = 0

        self.pub = rospy.Publisher(self.out_topic, LaserScan, queue_size=2)
        self.sub = rospy.Subscriber(self.in_topic, LaserScan, self.cb, queue_size=5)

        rospy.loginfo("[scan_filter] %s -> %s, window=%d (延迟约 %.1fs)",
                      self.in_topic, self.out_topic, win, (win - 1) / 2 * 0.1)

        # 每 30 秒报一次运行状态，便于长时间挂机时确认还活着
        rospy.Timer(rospy.Duration(30.0), self.report)

    def cb(self, msg):
        n = len(msg.ranges)
        if n == 0:
            return
        # 扫描长度变化（重新配置过）时清空历史，避免维度不匹配
        if self.nbins is not None and n != self.nbins:
            rospy.logwarn("[scan_filter] bin 数 %d -> %d，清空历史", self.nbins, n)
            self.buf.clear()
        self.nbins = n

        r = np.array(msg.ranges, dtype=np.float64)
        # inf / nan / 超范围 一律当无效值，中值计算时忽略
        r[~np.isfinite(r)] = np.nan
        r[(r < msg.range_min) | (r > msg.range_max)] = np.nan

        self.buf.append(r)
        self.frames_in += 1

        if len(self.buf) < 2:
            return

        stack = np.vstack(list(self.buf))
        with np.errstate(all='ignore'):
            med = np.nanmedian(stack, axis=0)

        # 整个窗口都没有有效值的 bin 输出 inf，交给下游按 range_max 过滤
        med[np.isnan(med)] = np.inf

        msg.ranges = [float(x) for x in med]
        self.pub.publish(msg)
        self.frames_out += 1

    def report(self, _evt):
        if self.frames_in == 0:
            rospy.logwarn("[scan_filter] 30 秒内没收到 %s，检查上游节点", self.in_topic)
            return
        valid = 0
        if self.buf:
            last = self.buf[-1]
            valid = int(np.isfinite(last).sum())
        rospy.loginfo("[scan_filter] 已处理 %d 帧, 输出 %d 帧, 最近一帧有效 bin %d/%d",
                      self.frames_in, self.frames_out, valid, self.nbins or 0)


if __name__ == '__main__':
    rospy.init_node('scan_median_filter', anonymous=False)
    ScanMedianFilter()
    rospy.spin()
