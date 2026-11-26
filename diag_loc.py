#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
diag_loc.py -- 定位漂移根因诊断（只读，不动车）

测三件事：
  1. /scan 的实际角度覆盖、有效束比例、静止时帧间 RMS
  2. /livox/lidar 点云里地面的倾角（判断静态 TF 里 rpy=0 对不对）
  3. 静止 30 秒内 rf2o 输出的累积漂移率

用法:
  python3 diag_loc.py            # 默认测 20 秒
  python3 diag_loc.py --secs 40
"""
import argparse
import math
import sys
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2

FIELDS = ('x', 'y', 'z')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Diag(object):
    def __init__(self, secs, topics, odom_topic='/odom'):
        self.secs = secs
        self.scans = {t: [] for t in topics}
        self.lag = {t: [] for t in topics}
        self.cloud = None
        self.odom = []          # (t, x, y, yaw)
        for t in topics:
            rospy.Subscriber(t, LaserScan,
                             lambda m, t=t: self._scan_cb(t, m), queue_size=20)
        rospy.Subscriber('/livox/lidar', PointCloud2, self._cloud_cb, queue_size=2)
        rospy.Subscriber(odom_topic, Odometry, self._odom_cb, queue_size=20)

    def _scan_cb(self, topic, m):
        self.scans[topic].append(m)
        self.lag[topic].append((rospy.Time.now() - m.header.stamp).to_sec())

    def _cloud_cb(self, m):
        if self.cloud is None:
            self.cloud = m

    def _odom_cb(self, m):
        p = m.pose.pose
        self.odom.append((time.time(), p.position.x, p.position.y,
                          yaw_of(p.orientation)))


def report_scan(scans, lags, tag=''):
    if not scans:
        print('  %s 没数据' % (tag or '/scan'))
        return
    s = scans[-1]
    r = np.array(s.ranges, dtype=np.float64)
    n = len(r)
    ang = s.angle_min + s.angle_increment * np.arange(n)
    good = np.isfinite(r) & (r >= s.range_min) & (r <= s.range_max)
    print('  [%s] 束数 %d | angle_min %.3f rad (%.1f°) | angle_max %.3f (%.1f°)'
          % (tag, n, s.angle_min, math.degrees(s.angle_min),
             s.angle_max, math.degrees(s.angle_max)))
    print('  视野 %6.1f° | 有效束 %d (%.0f%%) | 有效角跨度 %.1f°'
          % (math.degrees(s.angle_max - s.angle_min), good.sum(),
             100.0 * good.sum() / n,
             math.degrees(np.ptp(ang[good])) if good.any() else 0.0))
    if good.any():
        print('  距离 中位 %.2fm  最小 %.2fm  最大 %.2fm'
              % (np.median(r[good]), r[good].min(), r[good].max()))

    # 分 24 个 15° 扇区，看有效束在方位上的分布（哪一块是空的）
    nb = 24
    idx = np.clip(((ang + math.pi) / (2 * math.pi) * nb).astype(int), 0, nb - 1)
    cnt = np.bincount(idx[good], minlength=nb)
    tot = np.bincount(idx, minlength=nb)
    frac = cnt / np.maximum(tot, 1)
    bar = ''.join('#' if f > 0.8 else ('+' if f > 0.4 else ('.' if f > 0.05 else ' '))
                  for f in frac)
    print('  方位覆盖(每格15°，从-180°到+180°): |%s|' % bar)
    empty = [i for i in range(nb) if frac[i] < 0.05]
    if empty:
        segs = []
        start = empty[0]
        prev = empty[0]
        for i in empty[1:]:
            if i == prev + 1:
                prev = i
                continue
            segs.append((start, prev))
            start = prev = i
        segs.append((start, prev))
        txt = ', '.join('%.0f°~%.0f°' % (-180 + 15 * a, -180 + 15 * (b + 1))
                        for a, b in segs)
        print('  没有回波的方位: %s' % txt)
    if lags:
        print('  延迟（收到时刻 - 数据时刻）中位 %.0fms'
              % (np.median(lags) * 1000))

    # 帧间稳定性（只比都有效的 bin）
    if len(scans) >= 5:
        ref = np.array(scans[-5].ranges, dtype=np.float64)
        both = np.isfinite(ref) & np.isfinite(r) & (ref >= s.range_min) \
            & (r >= s.range_min)
        if both.sum() > 10:
            d = np.abs(r[both] - ref[both])
            print('  帧间差(0.4s) 中位 %.1fcm  p90 %.1fcm  最大 %.1fcm'
                  % (np.median(d) * 100, np.percentile(d, 90) * 100,
                     d.max() * 100))


def cloud_to_xyz(msg):
    """不依赖 ros_numpy，按 fields 里的 offset 直接切 float32。"""
    off = {f.name: f.offset for f in msg.fields}
    if not all(k in off for k in FIELDS):
        raise RuntimeError('点云缺 x/y/z 字段: %s'
                           % [f.name for f in msg.fields])
    step = msg.point_step
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    buf = buf[:n * step].reshape(n, step)
    cols = []
    for k in FIELDS:
        o = off[k]
        cols.append(buf[:, o:o + 4].copy().view(np.float32).ravel())
    a = np.stack(cols, axis=1).astype(np.float64)
    return a[np.isfinite(a).all(axis=1)]


def report_ground(cloud):
    if cloud is None:
        print('  点云没数据')
        return
    try:
        arr = cloud_to_xyz(cloud)
    except Exception as e:
        print('  点云解析失败: %s' % e)
        return
    x, y, z = arr[:, 0], arr[:, 1], arr[:, 2]
    r = np.hypot(x, y)
    # 地面候选：半径 1.0~4.5m，z 落在很低的一层
    m = (r > 1.0) & (r < 4.5) & (z > -1.5) & (z < 0.0)
    print('  点云 %d 点 | 地面候选 %d 点（1~4.5m, z<0）' % (len(arr), m.sum()))
    if m.sum() < 200:
        print('  地面点太少，雷达可能看不到地（或被 min_height 切掉了）')
        return
    P = arr[m][:, :3]
    # 两轮最小二乘 + 剔除离群
    for it in range(3):
        c = P.mean(axis=0)
        u, s, vt = np.linalg.svd(P - c)
        nrm = vt[2]
        if nrm[2] < 0:
            nrm = -nrm
        d = (P - c).dot(nrm)
        keep = np.abs(d) < max(0.05, 2.5 * np.std(d))
        P = P[keep]
    tilt = math.degrees(math.acos(min(1.0, abs(nrm[2]))))
    # 法向的水平分量指向哪边 => 平面朝哪边低
    print('  地面法向 (%.4f, %.4f, %.4f) | 相对雷达 z 轴倾角 %.2f°'
          % (nrm[0], nrm[1], nrm[2], tilt))
    print('  该倾角的水平指向 %.1f°（=法向 xy 的方位角；0°=正前 +x）'
          % math.degrees(math.atan2(nrm[1], nrm[0])))
    print('  拟合残差 std %.1fcm' % (np.std(d) * 100))


def report_odom(odom):
    if len(odom) < 10:
        print('  里程计数据不足（话题可能不对）')
        return
    t0, x0, y0, yaw0 = odom[0]
    t1, x1, y1, yaw1 = odom[-1]
    dt = t1 - t0
    dyaw = math.degrees(yaw1 - yaw0)
    # 单调性：整体漂移是不是一直朝一个方向
    yaws = np.array([o[3] for o in odom])
    dy = np.diff(yaws)
    same = (dy < 0).sum() / max(len(dy), 1)
    print('  %.1fs 内: 位置漂移 %.1fcm | 航向漂移 %+.3f° (%.3f°/s)'
          % (dt, math.hypot(x1 - x0, y1 - y0) * 100, dyaw, dyaw / dt))
    print('  航向增量里朝同一方向的比例 %.0f%%（>90%% 就是系统性偏置，'
          '不是随机噪声）' % (max(same, 1 - same) * 100))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=20.0)
    ap.add_argument('--topics', default='/scan,/scan_filtered',
                    help='要对比的 scan 话题，逗号分隔')
    ap.add_argument('--odom-topic', default='/odom', help='里程计话题')
    args = ap.parse_args()
    topics = [t.strip() for t in args.topics.split(',') if t.strip()]
    rospy.init_node('diag_loc', anonymous=True)
    d = Diag(args.secs, topics, args.odom_topic)
    print('采样 %.0f 秒…（车必须静止）' % args.secs)
    rospy.sleep(args.secs)

    print('\n===== scan 质量 =====')
    for t in topics:
        report_scan(d.scans[t], d.lag[t], t)
        print()
    print('===== 地面倾角（判断静态 TF 的 rpy 对不对）=====')
    report_ground(d.cloud)
    print('\n===== rf2o 静止漂移 =====')
    report_odom(d.odom)


if __name__ == '__main__':
    sys.exit(main() or 0)
