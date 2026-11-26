#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scan_loc.py -- 用「扫描对地图」匹配替代 AMCL 做定位

【为什么换掉 AMCL】
  现场症状：车走直线时航向一直在慢慢偏，倒车回来车头不正。
  拆开看是两个原因叠在一起：

  1) 激光只有 195°（angle_min/max=±1.7），车后 165° 没有任何约束。
     AMCL 是粒子滤波，位姿靠"上一帧 + odom 增量"往前推，激光只是
     把粒子往正确方向拽。后向看不见时 yaw 只能靠 odom 猜，odom 的
     航向误差就一路累积 —— 表现为"稳定地朝一个方向漂"。
  2) AMCL 的粒子会塌缩。recovery_alpha_* 一关，粒子全挤在 odom 附近，
     这时它跟纯 odom 没区别；而打开又会在走廊里跳 3 米。

【这里的做法：每帧独立对全局地图匹配，误差不累积】
  AMCL 是"递推"（这一帧 = 上一帧 + 运动 + 修正），错一次会带进下一帧。
  这个节点是"每帧重新定位"：给定 odom 给的初值，在初值附近做一次
  确定性搜索，直接和静态地图对齐。上一帧算错了不会累积到下一帧，
  因为下一帧又从地图重新找。

  打分函数是"墙的软距离场"（AMCL 里叫 likelihood_field）：
  地图上的障碍先做两次模糊，得到一个 0~1 的场，越靠近墙分数越高。
  把扫描点按候选位姿投到地图上取这个场，取平均分。分最高的位姿就是解。

【搜索顺序：先转后平】
  长走廊里 x 方向几乎没有约束（墙沿 x 铺开，挪动 10cm 分数不怎么变），
  但 yaw 有强约束（歪一点墙线就分叉）。所以先在 yaw 上粗搜，再在
  xy 上补。三层由粗到细：±5° / 0.7° 步长 → ±1° / 0.15° → ±0.2° / 0.05°。

【不会跳变】
  每次结果相对上一次的变化率有限幅（默认 12cm / 4°每帧）。走廊里
  偶尔匹配到隔壁走廊的墙，也只是慢慢被拉过去，不会整台车瞬移。

【没有初始位姿时自动全局定位】
  地图有效区只有 21×18m，全局搜（5°/0.4m 栅格）几秒就能算完，
  给出得分最高的峰；峰不够突出（最高/次高 < 1.25）就等 /initialpose。
  比 AMCL 每次都要人在 rviz 里点一下省事。

用法:
  python3 ~/iqr/scan_loc.py                     # 自动全局定位
  python3 ~/iqr/scan_loc.py --init 0 0 0        # 指定初始位姿
  python3 ~/iqr/scan_loc.py --no-tf             # 只算不发 TF（先看分数）

参数:
  --scan-topic   默认 /scan_filtered
  --max-range    只用 12m 以内的点
  --n-beams      每帧取多少个点参与匹配（默认 180）
  --k-pos        结果平滑系数，1.0=完全相信单帧（默认 0.8）
  --max-step     每帧最大位置修正 m（默认 0.12）
  --max-turn     每帧最大航向修正 °（默认 4.0）
"""

import argparse
import math
import sys
import time

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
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


def quat_of(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def box_blur(a, r):
    """可分离均值滤波，用累加和实现，O(N)。两次≈高斯。"""
    if r <= 0:
        return a
    k = 2 * r + 1
    p = np.pad(a, ((0, 0), (r, r)), mode='constant')
    c = np.cumsum(p, axis=1, dtype=np.float32)
    z = np.zeros((c.shape[0], 1), dtype=np.float32)
    c = np.concatenate([z, c], axis=1)
    a = (c[:, k:] - c[:, :-k]) / float(k)

    p = np.pad(a, ((r, r), (0, 0)), mode='constant')
    c = np.cumsum(p, axis=0, dtype=np.float32)
    z = np.zeros((1, c.shape[1]), dtype=np.float32)
    c = np.concatenate([z, c], axis=0)
    a = (c[k:] - c[:-k]) / float(k)
    return a


def edt(occ, res):
    """到最近障碍的近似欧氏距离（4 邻域 chamfer，两遍扫描）。

    一开始用的是"模糊占据图"，结果分数被摊平到 0.1 上下，好坏位姿拉不开
    差距（地图里障碍只占 1%，再一模糊就全接近 0）。距离场是每一格直接
    存"离墙多远"，贴墙=0、离墙 0.2m=0.2m，区分度好得多。

    水平方向用 accumulate 一次算完所有行，垂直方向只能逐行推进，两遍共
    约 950 次 numpy 调用，543×472 的图 40ms 左右，只在启动时算一次。
    """
    h, w = occ.shape
    INF = 1e6
    d = np.where(occ, 0.0, INF).astype(np.float32)
    idx_w = np.arange(w, dtype=np.float32)

    # 前向：从上、从左传下来
    for i in range(h):
        if i > 0:
            np.minimum(d[i], d[i - 1] + 1.0, out=d[i])
        d[i] = np.minimum.accumulate(d[i] - idx_w) + idx_w
    # 后向：从下、从右传回来
    for i in range(h - 1, -1, -1):
        if i < h - 1:
            np.minimum(d[i], d[i + 1] + 1.0, out=d[i])
        d[i] = (np.minimum.accumulate((d[i] + idx_w)[::-1])[::-1] - idx_w)
    return d * res


class SoftGrid(object):
    """地图的"墙距离场"：0=贴墙，越大越远；再转成 0~1 的得分场。"""

    def __init__(self, msg, margin=3.0, sigma=0.18):
        res = msg.info.resolution
        w, h = msg.info.width, msg.info.height
        data = np.array(msg.data, dtype=np.int8).reshape(h, w)

        # 原图 4000x4000 里 99.7% 是未知格，先裁到"有障碍的包围盒 + margin"，
        # 否则距离场白算 1600 万格。
        occ = (data > 50)
        ys, xs = np.where(occ)
        if len(xs) == 0:
            raise RuntimeError('地图里没有任何障碍格，检查 map_server 的 yaml')
        m = int(margin / res)
        x0 = max(xs.min() - m, 0)
        x1 = min(xs.max() + m + 1, w)
        y0 = max(ys.min() - m, 0)
        y1 = min(ys.max() + m + 1, h)

        self.ox = msg.info.origin.position.x + x0 * res
        self.oy = msg.info.origin.position.y + y0 * res
        self.res = res
        sub = occ[y0:y1, x0:x1]
        self.h, self.w = sub.shape

        dist = edt(sub, res)
        # 得分场：贴墙 1.0，离墙 σ 处 0.61，2σ 处 0.13
        self.field = np.exp(-(dist ** 2) / (2.0 * sigma ** 2)).astype(np.float32)
        self.sigma = sigma

        self.info = ('%dx%d 格 / %.1f×%.1f m / 原点 (%.1f, %.1f) / σ=%.2fm'
                     % (self.w, self.h, self.w * res, self.h * res,
                        self.ox, self.oy, sigma))

    def sample(self, x, y):
        """双线性取值。返回 (值, 是否在地图内)。"""
        fx = (x - self.ox) / self.res - 0.5
        fy = (y - self.oy) / self.res - 0.5
        i0 = np.floor(fx).astype(np.int32)
        j0 = np.floor(fy).astype(np.int32)
        tx = fx - i0
        ty = fy - j0
        ok = (i0 >= 0) & (i0 < self.w - 1) & (j0 >= 0) & (j0 < self.h - 1)
        i0c = np.clip(i0, 0, self.w - 2)
        j0c = np.clip(j0, 0, self.h - 2)
        f = self.field
        v = (f[j0c, i0c] * (1 - tx) * (1 - ty)
             + f[j0c, i0c + 1] * tx * (1 - ty)
             + f[j0c + 1, i0c] * (1 - tx) * ty
             + f[j0c + 1, i0c + 1] * tx * ty)
        return v, ok


class ScanLoc(object):

    def __init__(self, args):
        self.a = args
        self.grid = None
        self.pose = None          # (x, y, yaw) map -> base_link
        self.pose_t = None        # 该位姿对应的时间
        self.map_to_odom = None   # (x, y, yaw)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf)
        self.last = None          # 上一帧结果，限幅用
        self.last_global = 0.0
        self._ext = None          # base_link <- 雷达 的外参缓存
        self._last_odom = (0.0, 0.0, 0.0)

        self.st = {'n': 0, 'score': 0.0, 'low': 0, 't': time.time(),
                   'ms': 0.0}

        self.pub_pose = rospy.Publisher('/scan_loc/pose',
                                        PoseWithCovarianceStamped, queue_size=2)
        self.tf_br = tf2_ros.TransformBroadcaster() if not args.no_tf else None

        rospy.Subscriber('/map', OccupancyGrid, self._map_cb, queue_size=3)
        rospy.Subscriber(args.scan_topic, LaserScan, self._scan_cb,
                         queue_size=3)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped,
                         self._init_cb, queue_size=2)

        # TF 用独立定时器发，不跟着 scan 走 —— move_base 要 20~30Hz 的
        # map->odom，只靠 10Hz 的 scan 会卡控制环。
        rospy.Timer(rospy.Duration(1.0 / args.tf_rate), self._tf_tick)
        rospy.Timer(rospy.Duration(5.0), self._report)

    # ---------------- 输入 ----------------
    def _map_cb(self, msg):
        self.grid = SoftGrid(msg, self.a.margin)
        rospy.loginfo('地图就绪: %s', self.grid.info)

    def _init_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.pose_t = rospy.Time.now()
        rospy.loginfo('收到初始位姿 (%.2f, %.2f, %.1f°)', self.pose[0],
                      self.pose[1], math.degrees(self.pose[2]))

    def _odom_pose(self, stamp=None):
        """odom -> base_link"""
        try:
            if stamp is not None:
                tr = self.tf_buf.lookup_transform('odom', 'base_link', stamp,
                                                  rospy.Duration(0.05))
            else:
                tr = self.tf_buf.lookup_transform('odom', 'base_link',
                                                  rospy.Time(0),
                                                  rospy.Duration(0.05))
        except Exception:
            return None
        t = tr.transform
        return (t.translation.x, t.translation.y,
                yaw_of(t.rotation))

    def _extrinsic(self, frame):
        """base_link <- 雷达 的平移与航向（雷达装车前 0.30m，必须补）。

        /scan 的 frame_id 是 livox_frame 而不是 base_link：点在雷达坐标系里，
        直接把点当车体系用，等于认为雷达就在车中心 —— 所有点整体前移 30cm，
        匹配会把车往后退 30cm 找补偿，看起来就是"位姿自己往一个方向滑"。
        """
        if self._ext is not None:
            return self._ext
        if frame in ('base_link', 'base_footprint'):
            self._ext = (0.0, 0.0, 0.0)
            return self._ext
        try:
            tr = self.tf_buf.lookup_transform('base_link', frame,
                                              rospy.Time(0),
                                              rospy.Duration(0.5))
        except Exception as e:
            rospy.logwarn_throttle(5.0, '拿不到 base_link<-%s 外参: %s',
                                   frame, e)
            return None
        t = tr.transform
        self._ext = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        rospy.loginfo('雷达外参 base_link<-%s: (%.3f, %.3f, %.1f°)', frame,
                      self._ext[0], self._ext[1],
                      math.degrees(self._ext[2]))
        return self._ext

    def _scan_cb(self, msg):
        if self.grid is None:
            return
        r = np.asarray(msg.ranges, dtype=np.float64)
        n = len(r)
        if n == 0:
            return
        ang = msg.angle_min + msg.angle_increment * np.arange(n)
        good = np.isfinite(r) & (r >= max(msg.range_min, 0.55)) \
            & (r <= self.a.max_range)
        idx = np.where(good)[0]
        if len(idx) < 30:
            return
        # 按角度等间隔抽点（不是按索引），避免某些角度点密就占权重
        if len(idx) > self.a.n_beams:
            pick = np.linspace(0, len(idx) - 1, self.a.n_beams).astype(int)
            idx = idx[pick]
        a = ang[idx]
        rr = r[idx]
        px = rr * np.cos(a)
        py = rr * np.sin(a)
        # 雷达系 -> 车体系
        ext = self._extrinsic(msg.header.frame_id)
        if ext is None:
            return
        ex, ey, eyaw = ext
        if abs(eyaw) > 1e-9 or ex or ey:
            c, s = math.cos(eyaw), math.sin(eyaw)
            pts = np.stack([c * px - s * py + ex, s * px + c * py + ey], axis=1)
        else:
            pts = np.stack([px, py], axis=1)

        odom = self._odom_pose(msg.header.stamp)
        if odom is None:
            odom = self._odom_pose()
        if odom is None:
            return

        t0 = time.time()
        if self.pose is None:
            if not self.a.auto_init:
                return
            # 全局搜索一次 0.6s，失败后不要每帧都重算（会把 10Hz 拖死）
            if t0 - self.last_global < 3.0:
                return
            self.last_global = t0
            got = self._global_init(pts, odom)
            if got is None:
                return
            self.pose = got
            self.pose_t = msg.header.stamp
            rospy.loginfo('全局定位成功 (%.2f, %.2f, %.1f°)', got[0], got[1],
                          math.degrees(got[2]))
        else:
            # 初值 = 上帧解 + 这段时间 odom 的增量（把 odom 当"运动预测"）
            pred = self._predict(odom, msg.header.stamp)
            if self.a.debug:
                dj = math.hypot(pred[0] - self.pose[0], pred[1] - self.pose[1])
                if dj > 0.03 or abs(wrap_pi(pred[2] - self.pose[2])) > 0.05:
                    rospy.logwarn('pred 与上帧位姿差 %.0fcm %.1f° '
                                  '(odom 变化 %.3f,%.3f,%.2f°)',
                                  dj * 100,
                                  math.degrees(wrap_pi(pred[2] - self.pose[2])),
                                  odom[0] - self._last_odom[0],
                                  odom[1] - self._last_odom[1],
                                  math.degrees(wrap_pi(odom[2]
                                                       - self._last_odom[2])))
            best, score = self._match(pts, pred)
            self.st['ms'] = (time.time() - t0) * 1000
            self.st['n'] += 1
            self.st['score'] = score
            if self.a.debug and self.st['n'] % 5 == 0:
                m = self.map_to_odom or (0, 0, 0)
                rospy.loginfo('odom (%.2f,%.2f,%.1f°) m2o (%.2f,%.2f,%.1f°) '
                              'pred (%.2f,%.2f,%.1f°) -> (%.2f,%.2f,%.1f°) '
                              '分 %.2f 位移 %.0fcm',
                              odom[0], odom[1], math.degrees(odom[2]),
                              m[0], m[1], math.degrees(m[2]),
                              pred[0], pred[1], math.degrees(pred[2]),
                              best[0], best[1], math.degrees(best[2]), score,
                              math.hypot(best[0] - pred[0],
                                         best[1] - pred[1]) * 100)
            if score < self.a.min_score:
                self.st['low'] += 1
                rospy.logwarn_throttle(
                    3.0, '匹配分偏低 %.3f（<%0.2f），这一帧不更新位姿',
                    score, self.a.min_score)
                return
            self.pose = self._limit(best, self.pose)
            self.pose_t = msg.header.stamp

        self._update_map_to_odom(odom)
        self._last_odom = odom
        self._publish_pose(msg.header.stamp)

    # ---------------- 预测 ----------------
    def _predict(self, odom, stamp):
        """上帧 map 位姿 + odom 增量。"""
        if self.map_to_odom is None or self.pose_t is None:
            return self.pose
        # 上帧的 odom 位姿已经隐含在 map_to_odom 里：
        #   map_T_base = map_T_odom * odom_T_base
        m = self.map_to_odom
        c, s = math.cos(m[2]), math.sin(m[2])
        x = m[0] + c * odom[0] - s * odom[1]
        y = m[1] + s * odom[0] + c * odom[1]
        return (x, y, wrap_pi(m[2] + odom[2]))

    def _update_map_to_odom(self, odom):
        px, py, pyaw = self.pose
        ox, oy, oyaw = odom
        # T_map_odom = T_map_base ∘ inv(T_odom_base)
        #   航向: θ_m = θ_p - θ_o
        #   平移: t_m = t_p - R(θ_m)·t_o      ← 注意是 R(θ_m)，不是 R(θ_p)
        # 这里一度写成 R(θ_p)，两个系航向差 113°，R 差出来的平移就是 66cm，
        # 每帧凭空多 66cm 偏差，匹配从错位初值出发 → 位姿一路滑。
        th_m = wrap_pi(pyaw - oyaw)
        c, s = math.cos(th_m), math.sin(th_m)
        self.map_to_odom = (px - (c * ox - s * oy),
                            py - (s * ox + c * oy),
                            th_m)

    # ---------------- 限幅 ----------------
    def _limit(self, new, old):
        ex = new[0] - old[0]
        ey = new[1] - old[1]
        eyaw = wrap_pi(new[2] - old[2])
        k = self.a.k_pos
        ex, ey, eyaw = ex * k, ey * k, eyaw * k
        n = math.hypot(ex, ey)
        if n > self.a.max_step:
            ex *= self.a.max_step / n
            ey *= self.a.max_step / n
        lim = math.radians(self.a.max_turn)
        eyaw = max(-lim, min(lim, eyaw))
        return (old[0] + ex, old[1] + ey, wrap_pi(old[2] + eyaw))

    # ---------------- 匹配 ----------------
    def _score(self, poses, pts):
        """poses: (N,3)，pts: (M,2) 车体系。返回每候选的平均分。

        只统计落在裁剪后地图内的点：12m 的扫描在地图边缘会出界，
        如果按 0 计分，越靠边的候选越吃亏，等于给位姿加了个假引力。
        """
        th = poses[:, 2]
        c = np.cos(th)[:, None]
        s = np.sin(th)[:, None]
        X = poses[:, 0:1] + c * pts[None, :, 0] - s * pts[None, :, 1]
        Y = poses[:, 1:2] + s * pts[None, :, 0] + c * pts[None, :, 1]
        v, ok = self.grid.sample(X, Y)
        v = np.where(ok, v, 0.0)
        cnt = ok.sum(axis=1)
        # 取最好的 70% 点求平均：剩下 30% 多半是远处噪点或车身回波，
        # 直接平均会被这些点拖成一个常数，好坏位姿就拉不开差距了。
        m = v.shape[1]
        k = max(25, int(0.7 * m))
        k = min(k, m)
        top = np.partition(v, -k, axis=1)[:, -k:]
        return np.where(cnt >= 30, top.mean(axis=1), 0.0)

    def _match(self, pts, init):
        """三层由粗到细的确定性搜索。"""
        x, y, yaw = init
        best = init
        best_s = -1.0
        # (dθ 半宽°, 步数, dx 半宽 m, 每轴步数)
        stages = [(5.0, 13, 0.12, 5),
                  (1.0, 9, 0.04, 5),
                  (0.25, 7, 0.012, 5)]
        for dth, nth, dp, np_, in stages:
            ths = yaw + np.radians(np.linspace(-dth, dth, nth))
            dxs = x + np.linspace(-dp, dp, np_)
            dys = y + np.linspace(-dp, dp, np_)
            gx, gy, gt = np.meshgrid(dxs, dys, ths, indexing='ij')
            cand = np.stack([gx.ravel(), gy.ravel(), gt.ravel()], axis=1)
            sc = self._score(cand, pts)
            i = int(np.argmax(sc))
            # 每层都以上一层最优为中心继续细化。分数下降也不回退到粗层，
            # 因为粗层步长大、采样点也不同，分数不可直接比。
            x, y, yaw = float(cand[i, 0]), float(cand[i, 1]), float(cand[i, 2])
            best = (x, y, yaw)
            best_s = float(sc[i])
        return best, best_s

    def _global_init(self, pts, odom):
        """全图粗搜。地图只有二十来米，几秒能算完。"""
        a = self.a
        if self.grid is None:
            return None
        xs = np.arange(self.grid.ox + 0.3,
                       self.grid.ox + self.grid.w * self.grid.res - 0.3, 0.4)
        ys = np.arange(self.grid.oy + 0.3,
                       self.grid.oy + self.grid.h * self.grid.res - 0.3, 0.4)
        ths = np.radians(np.arange(-180, 180, 5.0))
        rospy.loginfo('全局定位搜索 %d×%d 位置 × %d 朝向 …',
                      len(xs), len(ys), len(ths))

        # 只在"地图上算得出分"的地方搜：先用少量点粗筛位置
        sub = pts[::max(1, len(pts) // 60)]
        best = None
        best_s = -1.0
        t0 = time.time()
        for th in ths:
            cand = np.array([[x, y, th] for x in xs for y in ys])
            sc = self._score(cand, sub)
            i = int(np.argmax(sc))
            if sc[i] > best_s:
                best_s = float(sc[i])
                best = (cand[i, 0], cand[i, 1], th)
        rospy.loginfo('全局粗搜 %.1fs，最高分 %.3f，再细化…',
                      time.time() - t0, best_s)

        fine, fs = self._match(pts, best)
        # 峰是否够突出：把最优点挪开 0.5m 再打一次分，差距太小就不可信
        alt = self._score(np.array([[fine[0] + 0.5, fine[1], fine[2]],
                                    [fine[0], fine[1] + 0.5, fine[2]]]), pts)
        if fs < a.min_score or fs - float(alt.max()) < 0.02:
            rospy.logwarn('全局定位不够可信 (%.3f vs %.3f)，请在 rviz 里给'
                          '一次 2D Pose Estimate', fs, float(alt.max()))
            return None
        return fine

    # ---------------- 输出 ----------------
    def _tf_tick(self, _evt):
        if self.map_to_odom is None or self.tf_br is None:
            return
        m = self.map_to_odom
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = m[0]
        t.transform.translation.y = m[1]
        qx, qy, qz, qw = quat_of(m[2])
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_br.sendTransform(t)

    def _publish_pose(self, stamp):
        p = PoseWithCovarianceStamped()
        p.header.stamp = stamp
        p.header.frame_id = 'map'
        p.pose.pose.position.x = self.pose[0]
        p.pose.pose.position.y = self.pose[1]
        qx, qy, qz, qw = quat_of(self.pose[2])
        p.pose.pose.orientation.x = qx
        p.pose.pose.orientation.y = qy
        p.pose.pose.orientation.z = qz
        p.pose.pose.orientation.w = qw
        p.pose.covariance[0] = 0.03 ** 2
        p.pose.covariance[7] = 0.03 ** 2
        p.pose.covariance[35] = math.radians(1.0) ** 2
        self.pub_pose.publish(p)

    def _report(self, _evt=None):
        if self.pose is None:
            rospy.loginfo('scan_loc 等待位姿…')
            return
        rospy.loginfo('scan_loc | (%.2f, %.2f, %.1f°) | 分数 %.2f | '
                      '%d 帧 低分 %d | %.1fms/帧',
                      self.pose[0], self.pose[1],
                      math.degrees(self.pose[2]), self.st['score'],
                      self.st['n'], self.st['low'], self.st['ms'])


def main():
    ap = argparse.ArgumentParser(description='扫描对地图定位（替代 AMCL）')
    ap.add_argument('--scan-topic', default='/scan_filtered')
    ap.add_argument('--max-range', type=float, default=12.0)
    ap.add_argument('--n-beams', type=int, default=180)
    ap.add_argument('--k-pos', type=float, default=0.8,
                    help='结果平滑系数，1.0=完全信单帧')
    ap.add_argument('--max-step', type=float, default=0.12,
                    help='每帧最大位置修正 m')
    ap.add_argument('--max-turn', type=float, default=4.0,
                    help='每帧最大航向修正 °')
    ap.add_argument('--min-score', type=float, default=0.35,
                    help='低于这个匹配分就认为丢了，不更新位姿')
    ap.add_argument('--margin', type=float, default=3.0,
                    help='地图裁剪时在障碍包围盒外留多少 m')
    ap.add_argument('--tf-rate', type=float, default=30.0)
    ap.add_argument('--init', type=float, nargs=3, default=None,
                    metavar=('X', 'Y', 'YAW_DEG'), help='直接指定初始位姿')
    ap.add_argument('--no-auto-init', dest='auto_init', action='store_false',
                    help='不做全图搜索，只等 /initialpose')
    ap.add_argument('--no-tf', action='store_true', help='不发 map->odom')
    ap.add_argument('--debug', action='store_true', help='打印每帧匹配细节')
    args = ap.parse_args()

    rospy.init_node('scan_loc', anonymous=False)
    node = ScanLoc(args)
    if args.init is not None:
        node.pose = (args.init[0], args.init[1],
                     math.radians(args.init[2]))
        node.pose_t = rospy.Time.now()
        rospy.loginfo('初始位姿由参数指定 (%.2f, %.2f, %.1f°)',
                      node.pose[0], node.pose[1], args.init[2])
    rospy.loginfo('scan_loc 启动 | %s | 取值 %.0f 点 %.0fm 内 | '
                  '限幅 %.0fcm/%.0f° | %s',
                  args.scan_topic, args.n_beams, args.max_range,
                  args.max_step * 100, args.max_turn,
                  '不做全局初搜' if not args.auto_init else '自动全局定位')
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
