#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
retrace.py -- 记住进来的路，沿原路倒出去

【场景】
  车正着开进窄通道 -> 在里头干活 -> 通道太窄，原地掉头必然撞（1.0x0.8m 车身
  + 0.6m 膨胀，转起来就没地方）-> 原样倒着退出来。

【关键点】
  倒车的时候，车头朝向和当初开进来时完全一样，只是 /cmd_vel 的 linear.x 取负。
  换句话说：把进来的轨迹 (x, y, yaw) 倒着走一遍，车就沿原路段退回去了。
  这比"给一个出口坐标"可靠，因为拐弯的位置、宽度全在轨迹里记着。

【五个动作】
  record    边走边记。订阅 map(或 odom) -> base_link，按 0.1m 间距采点，
            存成 ~/iqr/nav_traj.json。Ctrl+C 或 move_base 任务完成时自动保存。
            同时存两套坐标：points(记录时的 frame，本次立即回放用)
            和 points_map(地图系，跨会话复用的模板用)。
  goto      用 move_base 正常导航到模板起点。车不在通道口时先跑这个。
  forward   从起点正着走到终点，沿记录时的路径。纯追踪：
              目标点 = 轨迹上"往前 0.3m"的那个点
              phi    = 目标点相对车头的偏角
              v      = +speed * cos(phi)
  reverse   从终点倒回起点，就是上面那套取反：
              目标点 = 轨迹上"往后 0.3m"的那个点
              phi    = 目标点相对车尾的偏角
              v      = -speed * cos(phi)
  run       goto + forward 一条龙：先自己开过去，再沿路径走一遍。
  show      只打印轨迹信息，不动车。

【横移纠偏（forward / reverse 都生效）】
  光靠轨迹复现，横向误差在 10cm 量级；1.0m 通道减 0.8m 车身，单边净距
  本来就只有 10cm —— 纯跟踪必然擦墙。原来的补偿办法是把方向打个角度斜着
  走，但车身 1.0m 长，车头摆 8° 就横向扫出 14cm，纠偏动作本身就是碰撞源。

  ranger mini 是四轮四转，能整车平移（PARALLEL 模式，朝向锁死）。
  所以横向误差改成用横移吃掉：
      横向偏差 |e_lat| > --lat-trigger(6cm)
        -> 停车，发 linear.x=0.01 + linear.y=±v
        -> 底盘进 PARALLEL，整车横着挪到通道中线
        -> 挪到 |e_lat| < 2cm 收工，继续沿轨迹走
  平移不扫掠车身外廓，不额外占通道空间，这是四轮四转唯一真正的优势。

  触发条件（缺一不可）：
      两侧激光都量得到墙（否则没有"偏了多少"这个量）
      左右墙距之和 ≤ --lat-max-width(1.6m)（否则是房间不是通道）
      车身与路径夹角 ≤ --lat-yaw-max(8°)（歪着平移方向就没意义）
      距上次横移 > --lat-cooldown，且同一处没纠满 --lat-tries 次

  这只对"录过轨迹的窄通道"有效 —— 空旷处量不到两侧墙，e_lat 为 None，
  整段自动跳过，退回原来的纯轨迹跟踪。不需要手动分场景开关。
  横向距离用底盘自己的 /ranger_base_node/odom 增量闭环（横移时编码器 +
  舵角最可靠），不用 --frame 的位姿，避免 AMCL 跳变干扰。

  关掉：--no-lateral（回到原来的纯转向居中）

【关于坐标系（关键）】
  odom 每次开机从 0 开始，所以 odom 轨迹存下来只能在"这次上电"里用。
  要跨天、跨重启复用同一段路径，模板必须存 map 系。
  但 map 系受 AMCL 跳变影响，闭环控制里直接用会追错点。
  所以执行时这样处理：
      1. 从文件读 map 系的点
      2. 查一次 TF 得到当前 odom <- map 的变换
      3. 把整条路径一次性搬到 odom 系
      4. 之后所有控制都在 odom 里闭环
  这样既跨会话有效，又不受运行中 AMCL 跳变干扰。
  代价：如果启动时 AMCL 定位就不准，整条路径会整体平移，先对好 2D Pose Estimate。

【用法：录一次，以后反复用】
  # ---- 第一次：录模板（车在通道口起步）----
  python3 ~/iqr/retrace.py record --until-done --name 通道A

  # ---- 以后任意一天 ----
  # 一条命令搞定：自己去起点，再沿路径到终点
  python3 ~/iqr/retrace.py run --traj ~/iqr/traj_通道A.json

  # 分步做也行
  python3 ~/iqr/retrace.py goto    --traj ~/iqr/traj_通道A.json
  python3 ~/iqr/retrace.py forward --traj ~/iqr/traj_通道A.json

  # 从终点倒回来
  python3 ~/iqr/retrace.py reverse --traj ~/iqr/traj_通道A.json

  # 先看看会怎么走，不动车
  python3 ~/iqr/retrace.py show --traj ~/iqr/traj_通道A.json
  python3 ~/iqr/retrace.py run --traj ~/iqr/traj_通道A.json --dry-run

【记录时的 frame】
  record 的 --frame 只影响 points 那一套（当次立即回放用）。
  points_map 永远用地图系采，跟 --frame 无关 —— 模板靠它跨会话。

【安全】
  倒车方向是车尾，而 /scan 只覆盖车头 ±97°，车尾 165° 是盲区。
  所以回放时用 /scan_full（±180°）盯车尾 ±35°，距离小于 --safe-dist 就刹车。
  没有 /scan_full 时降级为不监护，会打红字警告 —— 这种时候务必慢速、有人看着。

【前提】
  roslaunch ranger_bringup scan_full.launch    # 倒车监护需要
  底盘、TF 正常。move_base 可以开着，脚本会先取消它的目标避免抢控制权。
"""

import argparse
import json
import math
import os
import signal
import sys
import time

try:
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
except ImportError:
    # 没 source ROS 时也允许跑 `show` 看轨迹文件内容，
    # 其余子命令会因为没有 rospy 直接用不了，会在启动时报错退出。
    rospy = None
    tf2_ros = None
    Twist = None
    Odometry = None
    LaserScan = None

try:
    # 只用来在日志里打 motion_mode，缺了不影响功能
    from ranger_msgs.msg import MotionState
except Exception:
    MotionState = None

MAX_REVERSE_SPEED = 0.35          # 倒车线速度上限
MAX_FORWARD_SPEED = 0.40          # 正向线速度上限
MAX_OMEGA = 0.78                  # 底盘角速度硬上限
IQD_DIR = os.path.expanduser('~/iqr')
DEFAULT_TRAJ = os.path.join(IQD_DIR, 'nav_traj.json')

# 记录用：位移超过这么多就采一个点
REC_MIN_STEP = 0.10               # m，走够 10cm 采一个点
REC_MIN_DYAW = math.radians(6.0)  # 原地转够 6° 只更新朝向，不新增点
REC_MIN_MOVE = 0.05               # m，小于这个算"没位移"
REC_SETTLE = 0.8                  # s，move_base 报到位后继续采这么久再收尾
REC_MIN_MAP_STEP = 0.02           # m，地图系模板里两点差小于这个视为重复


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def log(msg, *a):
    rospy.loginfo(msg, *a)


# ---------------------------------------------------------------- 激光监护
class SectorGuard(object):
    """盯行进方向的扇区，太近就刹车。

    direction=-1 盯车尾（倒车时用），direction=+1 盯车头（正向时用）。
    """

    def __init__(self, topic, stop_dist, sector_deg, direction=-1):
        self.stop_dist = stop_dist
        self.sector = math.radians(sector_deg)
        self.direction = direction
        self.min_dist = float('inf')
        self.got = False
        self._warned = False
        rospy.Subscriber(topic, LaserScan, self._cb, queue_size=5)

    def _cb(self, msg):
        self.got = True
        n = len(msg.ranges)
        if n == 0:
            return
        inc = msg.angle_increment
        best = float('inf')
        for i in range(n):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max):
                continue
            a = abs(msg.angle_min + i * inc)
            if self.direction < 0:
                hit = a >= math.pi - self.sector    # 车尾扇区
            else:
                hit = a <= self.sector              # 车头扇区
            if hit and r < best:
                best = r
        self.min_dist = best

    # 兼容旧名字
    @property
    def min_rear(self):
        return self.min_dist

    def safe(self):
        if not self.got:
            if not self._warned:
                rospy.logerr("没有 360° 激光！行进方向无监护。"
                             "先跑 roslaunch ranger_bringup scan_full.launch")
                self._warned = True
            return True
        return self.min_dist >= self.stop_dist


RearGuard = SectorGuard


# ---------------------------------------------------------------- 侧向贴墙
class WallFollower(object):
    """从 360° 激光量车身左右到墙的距离，把车拉回通道中间。

    为什么需要它:
      轨迹复现的横向误差在 10cm 量级，而 1.0m 通道减去 0.8m 车身，单边净距
      本来就只有 10cm —— 光靠记忆的线必然擦墙。
      通道两侧是墙，这是激光能直接量到的绝对参照，比轨迹准得多。

    怎么量:
      取 +90° 和 -90° 各自 ±sector 度扇区内所有有效读数，**取中位数**。
      不用最小值，是因为通道侧面可能有门框、线槽、凸出的支架，
      单个突出物会把最小值拉得很低，中位数不受影响。

    注意:
      激光装在车头前方约 0.3m（livox_frame），量到的是"车头位置"的通道宽度。
      直通道没问题；如果通道在车身范围内就拐弯，这个读数会滞后。
    """

    def __init__(self, topic, half_width, sector_deg=20.0,
                 valid_min=0.15, valid_max=3.0):
        self.half_width = half_width
        self.sector = math.radians(sector_deg)
        self.valid_min = valid_min
        self.valid_max = valid_max
        self.left = None
        self.right = None
        rospy.Subscriber(topic, LaserScan, self._cb, queue_size=2)

    def _side(self, msg, sign):
        """sign=+1 取左侧(+90°)，-1 取右侧(-90°)。返回中位数或 None。"""
        center = sign * math.pi / 2.0
        inc = msg.angle_increment
        vals = []
        for i in range(len(msg.ranges)):
            r = msg.ranges[i]
            if not (self.valid_min < r < self.valid_max):
                continue
            a = msg.angle_min + i * inc
            if abs(wrap_pi(a - center)) <= self.sector:
                vals.append(r)
        if len(vals) < 5:          # 点太少不采信，可能对着门洞或吸光面
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def _cb(self, msg):
        self.left = self._side(msg, +1)
        self.right = self._side(msg, -1)

    def offset(self):
        """横向偏移 e=(左-右)/2。正数=车偏右（左边远），需要往左拉。"""
        if self.left is None or self.right is None:
            return None
        return (self.left - self.right) / 2.0

    def clearance(self):
        """两侧最小净距 = 墙到车身侧面的距离。负数表示已经压线。"""
        if self.left is None or self.right is None:
            return None
        return min(self.left, self.right) - self.half_width


# ---------------------------------------------------------------- 安全框
class SafetyBox(object):
    """真正的避障检查：激光点落进"车身 + 行进方向余量"的矩形就报警。

    比只看车尾一个扇区严格得多 —— 侧后方、斜后方的障碍都能拦到。
    矩形在车身系里的范围:
        x ∈ [back, front]      默认 [-1.20, +0.60]  (车尾再放 0.8m)
        y ∈ [-half, +half]     默认 [-0.45, +0.45]  (车身 0.4 + 5cm 余量)

    激光点在 livox_frame 下（车头前 laser_x），换算到 base_link 时补上偏移。
    """

    def __init__(self, topic, back=-1.20, front=0.60, half=0.45, laser_x=0.3032):
        self.back = back
        self.front = front
        self.half = half
        self.laser_x = laser_x
        self.closest = float('inf')
        self.got = False
        rospy.Subscriber(topic, LaserScan, self._cb, queue_size=2)

    def _cb(self, msg):
        self.got = True
        inc = msg.angle_increment
        best = float('inf')
        for i in range(len(msg.ranges)):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max):
                continue
            a = msg.angle_min + i * inc
            # livox_frame -> base_link：只在 x 上平移
            bx = r * math.cos(a) + self.laser_x
            by = r * math.sin(a)
            if self.back <= bx <= self.front and -self.half <= by <= self.half:
                # 落在框内，记它到车身中心的距离（用于判断有多急）
                d = math.hypot(bx, by)
                if d < best:
                    best = d
        self.closest = best

    def intruded(self):
        return self.got and self.closest < float('inf')


# ---------------------------------------------------------------- 横移纠偏
class LateralMover(object):
    """PARALLEL 模式定距横移 —— 横向误差的直接执行机构。

    为什么纠偏要用横移，而不是把方向打死斜着走:
      转向纠偏的本质是"斜着走一段，用纵向路程换横向位移"。车身 1.0m 长，
      车头摆 8° 就横向扫出 0.14m —— 比它要纠正的那 6~10cm 误差还大。
      1.0m 通道减 0.8m 车身单边净距只剩 0.10m，转向纠偏在这里会
      "越纠越蹭"，转向带来的车头摆幅本身就是碰撞源。

      横移是朝向锁死、整车平移，车身外廓不扫掠，不额外占空间。
      这是 ranger mini 四轮四转相对差速底盘唯一真正的优势，用掉它。

    底盘怎么进这个模式（V2 固件，见 ranger_messenger.cpp 的 TwistCmdCallback）:
      linear.y != 0                    ->  PARALLEL
      ->  steer = atan(vy / vx)，四轮同向转过去，车身朝向不动
      驱动只看 linear.y 是否非零；linear.x 只有"正好为 0 且是 MiniV1"才会
      落到 SIDE_SLIP，所以这里给一个 1mm/s 的极小值只为避开那个分支。
      给 0.01 的代价是把 90° 掰成 85°，20cm 横移前窜 1.7cm。
      舵角上限 max_steer_angle_parallel = 1.570 rad = 89.95°。

    位移怎么量:
      订阅 /ranger_base_node/odom（底盘用编码器 + 舵角自己积分的，
      PARALLEL 下能正确累加横移量），投影到起步瞬间的车头系 y 轴。
      不用 --frame 的位姿，是因为横移过程中 map 系可能被 AMCL 跳变污染；
      底盘 odom 是横移这件事最直接的观测。实测 1m 横移两者只差 3mm，
      可以互为校验，所以这里信底盘、不被 AMCL 干扰。
    """

    def __init__(self, args, pub):
        self.args = args
        self.pub = pub
        self.odom = None          # (x, y, yaw) 底盘私有 odom
        self.mode = None
        rospy.Subscriber('/ranger_base_node/odom', Odometry,
                         self._odom_cb, queue_size=5)
        if MotionState is not None:
            rospy.Subscriber('/motion_state', MotionState,
                             self._mode_cb, queue_size=20)

    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _mode_cb(self, msg):
        self.mode = msg.motion_mode

    def ready(self, timeout=3.0):
        """等底盘 odom 上来。没有它就只能靠开环时间，不干。"""
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            if self.odom is not None:
                return True
            rospy.sleep(0.05)
        return False

    def stop(self, n=8):
        z = Twist()
        for _ in range(n):
            self.pub.publish(z)
            time.sleep(0.02)

    def _cruise(self, remain):
        """三段减速：远段巡航、中段减半、近段 5cm/s 蹭到位。"""
        a = self.args
        if remain > 0.25:
            return a.lat_speed
        if remain > 0.10:
            return max(0.06, a.lat_speed * 0.45)
        return 0.05

    def shift(self, dist, wall=None):
        """阻塞执行一次定距横移。dist>0 往车体左侧，<0 往右侧。

        返回 (ok, moved, reason)；moved 带符号，和 dist 同向为正。
        """
        a = self.args
        if self.odom is None:
            return False, 0.0, '底盘 odom 没数据'

        sign = 1.0 if dist > 0 else -1.0
        target = abs(dist)
        if target < a.lat_tol:
            return True, 0.0, '偏差已小于容差'

        x0, y0, yaw0 = self.odom
        rate = rospy.Rate(50)          # 横移距离短，控得比巡航细
        t0 = time.time()
        timeout = target / max(a.lat_speed, 0.05) * 4.0 + 6.0
        moved = 0.0
        ok = False
        reason = '循环意外退出'

        while not rospy.is_shutdown():
            if time.time() - t0 > timeout:
                reason = '超时'
                break
            if self.odom is None:
                rate.sleep()
                continue

            x, y, yaw = self.odom
            dx, dy = x - x0, y - y0
            c, s = math.cos(yaw0), math.sin(yaw0)
            moved = sign * (-s * dx + c * dy)      # 起始车头系 y 轴投影

            dyaw = math.degrees(wrap_pi(yaw - yaw0))
            if abs(dyaw) > a.lat_yaw_max + 4.0:
                reason = '车身跟着转了 %.1f°（PARALLEL 没锁住）' % dyaw
                break
            if moved > target + 0.30:
                reason = '冲过头 %.2fm' % moved
                break
            if moved < -0.10:
                # vy 的符号和"往哪边"对不上（底盘固件反了、或标定错）。
                # 继续发下去就是主动撞墙，立刻停。
                reason = '往反方向跑了 %.2fm' % -moved
                break

            remain = target - moved
            if remain <= a.lat_tol:
                ok = True
                reason = '到位'
                break

            # 横移方向上还有没有地方：激光到该侧墙的距离，扣掉车身半宽，
            # 再扣掉还要走的 remain，剩下的才是余量
            if wall is not None:
                side = wall.left if sign > 0 else wall.right
                if side is not None and \
                        side - remain - a.half_width < a.lat_clearance:
                    reason = '该侧净距不足（墙距 %.2fm）' % side
                    break

            cmd = Twist()
            cmd.linear.x = a.lat_vx                    # 只要不为 0，别进 SIDE_SLIP
            cmd.linear.y = sign * self._cruise(remain)
            cmd.angular.z = 0.0                        # PARALLEL 下它本来就被忽略
            self.pub.publish(cmd)
            rate.sleep()

        self.stop()
        time.sleep(0.2)                # 让底盘从 PARALLEL 退出来再回主循环
        return ok, moved, reason


# ---------------------------------------------------------------- 位姿源
class PoseSource(object):

    def __init__(self, frame):
        self.frame = frame
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf)

    def get(self, timeout=0.3):
        """返回 (x, y, yaw)；拿不到返回 None。"""
        try:
            tr = self.buf.lookup_transform(self.frame, 'base_link',
                                           rospy.Time(0), rospy.Duration(timeout))
        except Exception:
            return None
        p = tr.transform.translation
        return p.x, p.y, yaw_from_quat(tr.transform.rotation)

    def wait(self, timeout=8.0):
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            ps = self.get()
            if ps:
                return ps
            rospy.sleep(0.1)
        return None


# ---------------------------------------------------------------- 记录
class Recorder(object):

    def __init__(self, args):
        self.args = args
        self.src = PoseSource(args.frame)
        # 模板用的地图系位姿。frame 已经是 map 就共用一份，别重复建 listener。
        self.map_src = self.src if args.frame == 'map' else PoseSource('map')
        self.points = []        # 记录时的 frame（当次立即回放）
        self.points_map = []    # 地图系（跨会话模板）
        self.until_done = args.until_done
        self.done = False
        self.seen_active = False

        if self.until_done:
            from actionlib_msgs.msg import GoalStatusArray
            rospy.Subscriber('/move_base/status', GoalStatusArray, self._status_cb)

    def _map_point(self):
        """取一次地图系位姿，拿不到返回 None（会后续前向填充）。

        超时必须给得很短：map 系在 AMCL 起来之前根本不存在，
        用默认 0.3s 会让 20Hz 的采点循环每轮卡住 0.3 秒。
        """
        p = self.map_src.get(0.02)
        if p is None:
            return None
        return [round(p[0], 4), round(p[1], 4), round(p[2], 5)]

    def _status_cb(self, msg):
        # 必须先见过 ACTIVE(1)，避免节点刚起来时读到上一次任务的残留状态
        if not msg.status_list:
            return
        st = msg.status_list[-1].status
        if st == 1:
            self.seen_active = True
        elif self.seen_active and st in (2, 3, 4):
            # 2=PREEMPTED(被取消) 3=SUCCEEDED(到了) 4=ABORTED(放弃)
            # 三种都存盘：取消和失败也可能是你手动停下来的，轨迹照样有用
            self.done = True

    def save(self):
        if len(self.points) < 2:
            rospy.logwarn("轨迹点太少（%d 个），不保存。", len(self.points))
            return False
        # map 点可能中途才有（AMCL 起得晚），做前向填充保证和 points 等长
        mpts = list(self.points_map)
        if mpts and any(p is None for p in mpts):
            fill = next((p for p in mpts if p is not None), None)
            mpts = [] if fill is None else [p if p is not None else fill for p in mpts]

        # AMCL 不是每次采样都更新（update_min_d 默认 0.2m），按 10cm 采点时
        # 地图系会连着两三个点完全重合。这些点不会让模板变长也不会变短
        # （重复点贡献 0 长度），但会让点序列的弧长间隔忽长忽短，
        # 贴线拟合和最近点匹配都容易踩到边界。顺手去掉。
        # 注意：模板整体比 odom 短一截是 AMCL 滞后造成的，去重补不回来。
        if len(mpts) >= 6:
            dedup = [mpts[0]]
            for p in mpts[1:]:
                q = dedup[-1]
                if math.hypot(p[0] - q[0], p[1] - q[1]) >= REC_MIN_MAP_STEP:
                    dedup.append(p)
            if len(dedup) >= 5 and len(dedup) != len(mpts):
                rospy.loginfo("地图系模板去掉 %d 个重复点"
                              "（AMCL 更新间隔比采点间隔长）",
                              len(mpts) - len(dedup))
                mpts = dedup
        data = {
            'frame': self.args.frame,
            'created': time.strftime('%Y-%m-%d %H:%M:%S'),
            'min_step': REC_MIN_STEP,
            'points': self.points,
            'points_map': mpts,
        }
        if mpts:
            data['start_map'] = mpts[0]
            data['end_map'] = mpts[-1]
        with open(self.args.out, 'w') as f:
            json.dump(data, f)
        length = sum(math.hypot(self.points[i + 1][0] - self.points[i][0],
                                self.points[i + 1][1] - self.points[i][1])
                     for i in range(len(self.points) - 1))
        rospy.loginfo("已保存 %d 个点，总长 %.2f m -> %s",
                      len(self.points), length, self.args.out)
        if mpts:
            rospy.loginfo(
                "模板(地图系): 起点 (%.2f, %.2f, %.0f°) -> 终点 (%.2f, %.2f, %.0f°)",
                mpts[0][0], mpts[0][1], math.degrees(mpts[0][2]),
                mpts[-1][0], mpts[-1][1], math.degrees(mpts[-1][2]))
            rospy.loginfo("以后用 --traj %s 复用这一段", self.args.out)
        else:
            rospy.logwarn("没拿到 map 系位姿，只能当次用，跨重启会失效。"
                          "（AMCL 没起或没定位？）")
        return True

    def run(self):
        ps = self.src.wait(8.0)
        if ps is None:
            rospy.logerr("8 秒内拿不到 %s -> base_link，TF 或底盘没起？", self.args.frame)
            return 1

        rospy.loginfo("开始记录 [%s]，当前 (%.2f, %.2f, %.0f°)",
                      self.args.frame, ps[0], ps[1], math.degrees(ps[2]))
        rospy.loginfo("Ctrl+C 结束并保存；加 --until-done 则 move_base 到点自动保存")

        rate = rospy.Rate(20)
        last = ps
        self.points.append([round(ps[0], 4), round(ps[1], 4), round(ps[2], 5)])
        self.points_map.append(self._map_point())
        t_log = time.time()
        settle_until = None

        while not rospy.is_shutdown():
            # move_base 报到位之后不能立刻走人：车还在刹车滑行，而采点是
            # 按 10cm 一步走的，末点会比车的真实位置早一截。多采几秒把
            # 滑行段也收进来，倒车时才不会一给速度就先画个弧。
            if self.done:
                if settle_until is None:
                    rospy.loginfo("move_base 报到位，再采 %.1fs 收尾（等车身停稳）",
                                  REC_SETTLE)
                    settle_until = time.time() + REC_SETTLE
                elif time.time() >= settle_until:
                    break

            ps = self.src.get()
            if ps is None:
                rate.sleep()
                continue

            mp = self._map_point()

            # 位移或转角够大才记，避免原地抖动灌一堆重复点
            dist = math.hypot(ps[0] - last[0], ps[1] - last[1])
            dyaw = abs(wrap_pi(ps[2] - last[2]))
            if dist >= REC_MIN_STEP:
                self.points.append([round(ps[0], 4), round(ps[1], 4), round(ps[2], 5)])
                self.points_map.append(mp)
                last = ps
            elif dist < REC_MIN_MOVE and dyaw >= REC_MIN_DYAW:
                # 几乎没位移却在转：move_base 的 recovery 原地旋转、被人原地
                # 拨了方向、或者底盘原地打滑。这种点如果照记，回放时车会站在
                # 同一个地方反复扭，既别扭又容易刮墙。只更新末点朝向。
                self.points[-1][2] = round(ps[2], 5)
                if mp is not None:
                    self.points_map[-1] = mp
                last = ps

            if time.time() - t_log > 2.0:
                total = sum(math.hypot(self.points[i + 1][0] - self.points[i][0],
                                       self.points[i + 1][1] - self.points[i][1])
                            for i in range(len(self.points) - 1))
                rospy.loginfo("已记 %d 点 / %.2f m", len(self.points), total)
                t_log = time.time()
            rate.sleep()

        if self.done:
            rospy.loginfo("采集结束，补上真实停车点。")
            self._append_stop_point()
        self.save()
        return 0

    def _append_stop_point(self):
        """把车真正停住的位置补成末点。

        采点是按 REC_MIN_STEP(10cm) 走的，末点可能比车实际位置早 10cm。
        倒车前视只有 0.3m，这 10cm 会被放大成 20° 左右的偏角，一给速度
        车就先画个弧再走直线。补上以后末点误差降到 1~2cm。
        """
        ps = self.src.get(0.2)
        if ps is None or not self.points:
            return
        last = self.points[-1]
        gap = math.hypot(ps[0] - last[0], ps[1] - last[1])
        if gap < 0.005:
            return
        if gap > 0.40:
            rospy.logwarn("停车点离末点 %.0fcm，太远（车被挪过？），不补。",
                          gap * 100)
            return
        self.points.append([round(ps[0], 4), round(ps[1], 4), round(ps[2], 5)])
        self.points_map.append(self._map_point())
        rospy.loginfo("补停车点：末点前移 %.0fcm（采样步长 %.0fcm 留下的缺口）",
                      gap * 100, REC_MIN_STEP * 100)


# ---------------------------------------------------------------- 回放
class Retracer(object):
    """沿轨迹行驶。

    direction = +1 正向（起点 -> 终点）
    direction = -1 倒车（终点 -> 起点）

    控制一律在 --frame 里闭环。文件里如果带地图系模板，加载时一次性搬到
    当前 frame，之后 AMCL 中途怎么跳都不影响跟踪。
    """

    BOX_DFLT = (-1.20, 0.60)      # argparse 的默认值，用于判断用户有没有手动改

    def __init__(self, args, direction=-1):
        self.args = args
        self.direction = direction
        self.src = PoseSource(args.frame)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.guard = SectorGuard(args.scan_topic, args.safe_dist, args.sector,
                                 direction)
        self.wall = (None if args.no_wall else
                     WallFollower(args.scan_topic, args.half_width,
                                  args.wall_sector))

        back, front = args.box_back, args.box_front
        if direction > 0 and (back, front) == self.BOX_DFLT:
            # 用户没手动改过安全框，就按行驶方向翻转：
            # 倒车盯车尾 1.2m，正向盯车头 1.2m
            back, front = -front, -back
        self.box = (None if args.no_box else
                    SafetyBox(args.scan_topic, back=back, front=front,
                              half=args.box_half, laser_x=args.laser_x))

        # 横移纠偏。没有侧向量墙数据就没有"偏了多少"这个量，跟着关掉。
        self.lat = (None if (args.no_lateral or args.no_wall)
                    else LateralMover(args, self.pub))
        self.lat_t = 0.0            # 上次横移的时刻，冷却用
        self.lat_tries = 0          # 这一轮连续纠了几次，回中后清零

        self.traj = []
        self.idx = None             # 最近点索引
        self.traj_frame = None
        self.line = None            # 够直时拟合出的直线（贴线走）

    # ---- 轨迹 ----
    def _map_to_frame(self, pts):
        """把地图系点搬到当前 frame。返回 (ok, points, 说明)。"""
        if self.args.frame == 'map':
            return True, [list(p) for p in pts], "本来就在 map 系"
        try:
            tr = self.src.buf.lookup_transform(
                self.args.frame, 'map', rospy.Time(0), rospy.Duration(2.0))
        except Exception as e:
            return False, [], str(e)
        tx = tr.transform.translation.x
        ty = tr.transform.translation.y
        tyaw = yaw_from_quat(tr.transform.rotation)
        c, s = math.cos(tyaw), math.sin(tyaw)
        out = [[round(c * p[0] - s * p[1] + tx, 4),
                round(s * p[0] + c * p[1] + ty, 4),
                round(wrap_pi(p[2] + tyaw), 5)] for p in pts]
        return True, out, ("map->%s 平移(%.2f, %.2f) 转角%+.1f°"
                           % (self.args.frame, tx, ty, math.degrees(tyaw)))

    def load(self):
        if not os.path.exists(self.args.traj):
            rospy.logerr("找不到轨迹文件 %s，先用 retrace.py record 记一次。",
                         self.args.traj)
            return False
        with open(self.args.traj) as f:
            data = json.load(f)

        mpts = data.get('points_map') or []
        # 老文件（record 时还没做去重）里会有 AMCL 未更新留下的重复点。
        # 重复点本身不改变长度（贡献 0），但让点的弧长间隔忽长忽短，
        # 这里补一次去重，不用为了这点事重录。
        if len(mpts) >= 6:
            dedup = [mpts[0]]
            for p in mpts[1:]:
                q = dedup[-1]
                if math.hypot(p[0] - q[0], p[1] - q[1]) >= REC_MIN_MAP_STEP:
                    dedup.append(p)
            if len(dedup) >= 5 and len(dedup) != len(mpts):
                def _plen(ps):
                    return sum(math.hypot(ps[i + 1][0] - ps[i][0],
                                          ps[i + 1][1] - ps[i][1])
                               for i in range(len(ps) - 1))
                rospy.loginfo("模板里有 %d 个重合点，已合并（长度 %.2f m 不变）",
                              len(mpts) - len(dedup), _plen(dedup))
                mpts = dedup
        if len(mpts) >= 5:
            ok, traj, info = self._map_to_frame(mpts)
            if not ok:
                rospy.logerr("模板是地图系的，但查不到 map 变换（%s）。"
                             "AMCL 没定位？先在 rviz 里点 2D Pose Estimate。", info)
                return False
            self.traj = traj
            self.traj_frame = self.args.frame
            rospy.loginfo("用地图系模板执行: %s", info)
        else:
            if data.get('frame') != self.args.frame:
                rospy.logerr("轨迹是用 [%s] 记的，现在要用 [%s] 回放。"
                             "老文件没有地图系模板，只能加 --frame %s，"
                             "或重新 record 一次（新版会同时存地图系）。",
                             data.get('frame'), self.args.frame, data.get('frame'))
                return False
            self.traj = data['points']
            self.traj_frame = self.args.frame

        if len(self.traj) < 5:
            rospy.logerr("轨迹只有 %d 个点，太少。", len(self.traj))
            return False
        length = sum(math.hypot(self.traj[i + 1][0] - self.traj[i][0],
                                self.traj[i + 1][1] - self.traj[i][1])
                     for i in range(len(self.traj) - 1))
        rospy.loginfo("轨迹: %d 点, 总长 %.2f m, 记录于 %s",
                      len(self.traj), length, data.get('created'))
        rospy.loginfo("起点 (%.2f, %.2f, %.0f°)  终点 (%.2f, %.2f, %.0f°)  [%s]",
                      self.traj[0][0], self.traj[0][1],
                      math.degrees(self.traj[0][2]),
                      self.traj[-1][0], self.traj[-1][1],
                      math.degrees(self.traj[-1][2]), self.traj_frame)
        self._fit_line()
        return True

    # ---- 直线拟合 ----
    def _fit_line(self):
        """轨迹够直就拟合成一条直线，回放时直接贴这条线走。

        录的是直线，但点是按 10cm 从车的实际轨迹里采的，本身带着几厘米
        画龙（这条 traj_loop1_s1 就偏了 4.5cm，朝向还在 ±5° 之间摆）。
        按点纯追踪会把这几个厘米原样复制到倒车上，看着就是一路小幅修正。
        拟合成线之后目标点永远落在线上，倒出来的就是直线。
        """
        a = self.args
        self.line = None
        if len(self.traj) < 3 or a.straight == 'off':
            return

        p0 = (self.traj[0][0], self.traj[0][1])
        p1 = (self.traj[-1][0], self.traj[-1][1])
        chord = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if chord < 0.40:
            # 太短，量不出直线度，按点数走
            return

        ux, uy = (p1[0] - p0[0]) / chord, (p1[1] - p0[1]) / chord
        nx, ny = -uy, ux
        devs = [(p[0] - p0[0]) * nx + (p[1] - p0[1]) * ny for p in self.traj]
        max_dev = max(abs(v) for v in devs)
        bend = self._seg_len(0, len(self.traj) - 1) / chord

        if a.straight == 'auto' and (max_dev > a.straight_tol or bend > 1.05):
            rospy.loginfo("轨迹有弯（偏离弦线 %.0fcm，弯曲系数 %.3f），按点跟踪",
                          max_dev * 100, bend)
            return

        self.line = {
            'p0': p0, 'u': (ux, uy), 'n': (nx, ny), 'len': chord,
            'dev': max_dev, 'bend': bend, 'yaw': math.atan2(uy, ux),
        }
        rospy.loginfo("轨迹是直线（偏离 %.0fcm，长 %.2fm），贴线跟踪，前视 %.2fm",
                      max_dev * 100, chord, a.line_lookahead)

    def _nearest_idx(self, x, y):
        """在当前索引附近找最近点，限制搜索窗口避免跳到轨迹别处。"""
        n = len(self.traj)
        if self.idx is None:
            idx = min(range(n),
                      key=lambda i: (self.traj[i][0] - x) ** 2 + (self.traj[i][1] - y) ** 2)
        else:
            lo = max(0, self.idx - 40)
            hi = min(n - 1, self.idx + 40)
            idx = min(range(lo, hi + 1),
                      key=lambda i: (self.traj[i][0] - x) ** 2 + (self.traj[i][1] - y) ** 2)
        self.idx = idx
        return idx

    def _lookahead_idx(self, i, d, dist):
        """从第 i 点沿行驶方向走 dist 米，返回落到的点索引。

        不能简单地写成 i + d*3：点不是等距的（录完补的停车点就是 15cm
        一段），按点算会把实际前视距离拉长，起步那一下的偏角跟着变大。
        """
        n = len(self.traj)
        acc = 0.0
        j = i
        while 0 <= j + d <= n - 1 and acc < dist:
            k = j + d
            acc += math.hypot(self.traj[k][0] - self.traj[j][0],
                              self.traj[k][1] - self.traj[j][1])
            j = k
        return j

    # ---- 动作 ----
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
                rospy.loginfo("已取消 move_base 目标")
                time.sleep(0.4)
        except Exception as e:
            rospy.logwarn("取消 move_base 目标失败: %s", e)

    def _seg_len(self, i, j):
        """轨迹第 i 点到第 j 点的长度。"""
        lo, hi = (i, j) if i <= j else (j, i)
        return sum(math.hypot(self.traj[k + 1][0] - self.traj[k][0],
                              self.traj[k + 1][1] - self.traj[k][1])
                   for k in range(lo, hi))

    # ---- 横移纠偏 ----
    def _want_lateral(self, e_lat, e_yaw):
        """这一帧该不该停车横移一次。

        e_lat 是车身相对"两侧墙中线"的偏差，只有两侧都量得到墙才存在。
        这决定了横移纠偏天生只对通道内有效 —— 空旷处 laser 量不到墙，
        e_lat 为 None，整段自动退回纯轨迹跟踪，不需要用户手动开关。
        """
        a = self.args
        if self.lat is None or e_lat is None or self.wall is None:
            return False
        if abs(e_lat) <= a.lat_trigger:
            return False
        if self.wall.left is None or self.wall.right is None:
            return False
        # 两侧墙距加起来太大 = 不是通道，是房间或者岔口。
        # 这时候"居中线"没有意义，硬往里挪会开出原路。
        if self.wall.left + self.wall.right > a.lat_max_width:
            return False
        # 车身还斜着就先让它把方向摆正，否则平移方向的含义是歪的
        if abs(math.degrees(e_yaw)) > a.lat_yaw_max:
            return False
        if time.time() - self.lat_t < a.lat_cooldown:
            return False
        # 纠了这么多次还在偏 —— 那不是横向误差（可能是路径本身贴边、
        # 或者一侧是门洞量出了假墙距），再纠下去只会越走越远
        if self.lat_tries >= a.lat_tries:
            return False
        return True

    def run(self):
        a = self.args
        d = self.direction
        tag = "前进" if d > 0 else "倒车"

        if not self.load():
            return 1

        ps = self.src.wait(8.0)
        if ps is None:
            rospy.logerr("拿不到 %s -> base_link", a.frame)
            return 1
        x, y, yaw = ps
        rospy.loginfo("当前位姿 (%.2f, %.2f, %.0f°)", x, y, math.degrees(yaw))

        n = len(self.traj)
        self.idx = self._nearest_idx(x, y)
        gap = math.hypot(self.traj[self.idx][0] - x, self.traj[self.idx][1] - y)
        rospy.loginfo("匹配到轨迹第 %d/%d 点，横向偏离 %.2f m", self.idx, n - 1, gap)

        if gap > a.max_gap and not a.force:
            rospy.logerr("当前位置离轨迹 %.2f m（超过 --max-gap %.2f）。"
                         "先跑 goto 把车开到起点，或检查定位。要硬走加 --force。",
                         gap, a.max_gap)
            return 3

        if d < 0 and self.idx < 3 and not a.force:
            rospy.logwarn("已经接近轨迹起点，没什么可倒的。"
                          "（车确实在通道深处就加 --force）")
            return 2
        if d > 0 and self.idx >= n - 3 and not a.force:
            rospy.logwarn("已经接近轨迹终点，没得走了。（加 --force 强制）")
            return 2

        if a.dry_run:
            if d < 0:
                total = self._seg_len(0, self.idx)
                rospy.loginfo("[dry-run] 倒车：第 %d 点 -> 第 0 点，共 %.2f m，不动车",
                              self.idx, total)
            else:
                total = self._seg_len(self.idx, n - 1)
                rospy.loginfo("[dry-run] 正向：第 %d 点 -> 第 %d 点，共 %.2f m，不动车",
                              self.idx, n - 1, total)
            return 0

        self._cancel_move_base()

        # 横移要用底盘自己的 odom 闭环，没有就退回纯转向居中
        if self.lat is not None and not self.lat.ready(3.0):
            rospy.logwarn("拿不到 /ranger_base_node/odom，横移纠偏关闭，"
                          "退回纯转向居中（窄通道里会更贴墙）")
            self.lat = None

        speed = min(a.speed, MAX_FORWARD_SPEED if d > 0 else MAX_REVERSE_SPEED)
        rate = rospy.Rate(20)
        t0 = time.time()
        seg_len = (self._seg_len(self.idx, n - 1) if d > 0
                   else self._seg_len(0, self.idx))
        # 横移是停车做的，会额外吃时间：按最坏情况留预算，否则跑到一半
        # 被总超时掐掉，车正好停在通道里
        lat_budget = 0.0
        if self.lat is not None:
            lat_budget = a.lat_tries * (a.lat_max / max(a.lat_speed, 0.05) * 3.0
                                        + 5.0)
        timeout = max(30.0, seg_len / max(speed, 0.05) * 3.0) + lat_budget
        last_log = 0.0
        blocked_since = None

        rospy.loginfo("开始沿轨迹%s: %.2f m, 速度 %.2f m/s, 监护 %.2f m",
                      tag, seg_len, speed, a.safe_dist)
        if self.lat is not None:
            rospy.loginfo("横移纠偏已启用: 偏差 >%.0fcm 触发, 单次 ≤%.0fcm, "
                          "容差 %.0fcm, 降级转向增益 x%.1f",
                          a.lat_trigger * 100, a.lat_max * 100,
                          a.lat_tol * 100, a.lat_wall_scale)

        try:
            while not rospy.is_shutdown():
                if time.time() - t0 > timeout:
                    rospy.logwarn("超时 %.0fs，停下。", timeout)
                    break

                ps = self.src.get()
                if ps is None:
                    self._stop(2)
                    rospy.logwarn_throttle(1.0, "TF 断了，暂停")
                    continue

                x, y, yaw = ps
                idx_now = self._nearest_idx(x, y)

                end_pt = self.traj[-1] if d > 0 else self.traj[0]
                end_dist = math.hypot(end_pt[0] - x, end_pt[1] - y)

                along = None
                if self.line is not None:
                    # 直线模式：目标点永远落在拟合线上，前视固定多少米。
                    # 点序列里的画龙不参与控制，倒出来就是直的。
                    # 目标允许越过线段两端（外推），这样快到终点时车不会
                    # 因为"目标被夹在线段端点"而突然拐一下。
                    ln = self.line
                    rx, ry = x - ln['p0'][0], y - ln['p0'][1]
                    along = rx * ln['u'][0] + ry * ln['u'][1]
                    ts = along + d * a.line_lookahead
                    tx = ln['p0'][0] + ln['u'][0] * ts
                    ty = ln['p0'][1] + ln['u'][1] * ts
                    tyaw = ln['yaw']
                    at_end = True
                else:
                    # 沿行驶方向前视 lookahead 个点的距离（按米算，不是按点算）
                    tgt_idx = self._lookahead_idx(
                        idx_now, d, a.lookahead * REC_MIN_STEP)
                    tx, ty, tyaw = self.traj[tgt_idx]
                    at_end = (tgt_idx >= n - 1) if d > 0 else (tgt_idx <= 0)

                # 到终点了？（正向=末点，倒车=首点）
                # 贴线模式还要看沿轨迹方向的投影：end_dist 是直线距离，
                # 车横向偏 15cm 时它最小也就 15cm，stop_dist 收到 10cm
                # 以后永远降不下去，车会顺着线一直往外倒。沿方向到位
                # 就算到，横向那部分交给贴线本身和横移纠偏去收。
                reached = end_dist < a.stop_dist
                if not reached and along is not None:
                    end_along = 0.0 if d < 0 else self.line['len']
                    if abs(along - end_along) <= a.stop_dist:
                        reached = True
                        rospy.loginfo("沿轨迹方向已到位（偏差 %.2fm），"
                                      "横向差 %.2fm 不再等",
                                      abs(along - end_along),
                                      math.hypot(end_pt[0] - x, end_pt[1] - y))
                if at_end and reached:
                    rospy.loginfo("已到达轨迹%s，距 %.2f m",
                                  "终点" if d > 0 else "起点", end_dist)
                    break

                # 目标点换算到车身系
                dx, dy = tx - x, ty - y
                c, s = math.cos(-yaw), math.sin(-yaw)
                gx = c * dx - s * dy
                gy = s * dx + c * dy
                # d=-1 时 atan2(-gy,-gx) 等价于把目标方向转 180°，
                # 即"拿车尾当车头"看目标
                phi = math.atan2(d * gy, d * gx)
                e_yaw = wrap_pi(tyaw - yaw)

                # ---- 安全判决：安全框 > 侧向净距 ----
                hard_stop = None

                if self.box is not None and self.box.intruded():
                    hard_stop = "安全框内 %.2fm 处有障碍" % self.box.closest

                # 侧向读数一帧只取一次，下面居中控制与横移纠偏共用，
                # 免得两者看到的是不同时刻的墙距，互相打架
                e_lat = self.wall.offset() if self.wall is not None else None
                clr = self.wall.clearance() if self.wall is not None else None
                if hard_stop is None and clr is not None and clr < a.clear_stop:
                    hard_stop = "侧向净距只剩 %.2fm（车身快贴墙了）" % clr

                if hard_stop is not None:
                    # 先把速度归零（车尾监护单独看），给一个短暂的观察窗口
                    self._stop(4)
                    rospy.logerr_throttle(1.0, "%s，停车", hard_stop)
                    if blocked_since is None:
                        blocked_since = time.time()
                    elif time.time() - blocked_since > 3.0:
                        rospy.logerr("障碍持续 3 秒未解除，退出倒车。")
                        break
                    rate.sleep()
                    continue
                blocked_since = None

                # ---- 横移纠偏：横向误差超阈值就整车平移，别用转向硬拉 ----
                # 只有通道两侧都量得到墙、且宽度像通道时才触发；空旷处
                # e_lat 为 None，这一段整块跳过，行为退回到纯轨迹跟踪。
                if self._want_lateral(e_lat, e_yaw):
                    self._stop(4)
                    want = max(-a.lat_max, min(a.lat_max, e_lat))
                    rospy.loginfo(
                        "横向偏差 %+.0fcm 超过阈值 %.0fcm，横移纠偏 %+.0fcm"
                        "（第 %d 次）",
                        e_lat * 100, a.lat_trigger * 100, want * 100,
                        self.lat_tries + 1)
                    ok, mv, why = self.lat.shift(want, self.wall)
                    self.lat_t = time.time()
                    self.lat_tries += 1
                    if ok:
                        rospy.loginfo("横移完成 %+.0fcm（%s，mode=%s）",
                                      mv * 100, why, self.lat.mode)
                    else:
                        rospy.logwarn("横移未完成 %+.0fcm：%s",
                                      mv * 100, why)
                    rate.sleep()
                    continue
                # 已经拉回中间了就把计数清零，下次偏了还能再纠
                if e_lat is not None and abs(e_lat) < a.lat_trigger * 0.5:
                    self.lat_tries = 0

                # ---- 速度：行进方向越近越慢，不是到最后一刻才急停 ----
                near = self.guard.min_dist
                if near < a.safe_dist:
                    v_scale = 0.0
                elif near < a.slow_dist:
                    v_scale = (near - a.safe_dist) / max(a.slow_dist - a.safe_dist, 1e-3)
                else:
                    v_scale = 1.0

                if v_scale <= 0.0:
                    self._stop(4)
                    rospy.logerr_throttle(1.0, "%s方向 %.2fm 有障碍，停车",
                                          "车头" if d > 0 else "车尾", near)
                    if blocked_since is None:
                        blocked_since = time.time()
                    elif time.time() - blocked_since > 3.0:
                        rospy.logerr("障碍持续 3 秒，退出。")
                        break
                    rate.sleep()
                    continue
                blocked_since = None

                # ---- 末段按剩余距离减速 ----
                # 上面那个 v_scale 只看障碍距离，不管离终点还有多远，
                # 所以车是拿巡航速度一路怼到 stop_dist 才断油门的。
                # 0.18 m/s 断油门后还要滑 3~5cm，stop_dist 给多小都没用。
                # 这里按 end_dist 线性收油门，最后一段爬行过去。
                if end_dist < a.approach_dist:
                    v_scale *= max(0.20, end_dist / max(a.approach_dist, 1e-3))

                # ---- 角速度：轨迹方向 + 通道居中 ----
                w = a.k * phi + a.k_yaw * e_yaw
                if e_lat is not None:
                    # 开了横移纠偏的时候，横向误差的大头交给横移，转向项
                    # 只留一小份用来"别让它继续偏"。两份都按满增益给的话
                    # 会同时抢着修正同一个误差，必然过冲画龙。
                    gain = a.wall_gain
                    if self.lat is not None:
                        gain *= a.lat_wall_scale
                    # e_lat > 0 表示左边远、车偏右，要往左拉。
                    # 倒车时车尾往左 = 车头右转 = w 取负；正向时车头左转
                    # = w 取正。所以系数带行驶方向 d。
                    #
                    # 阻尼项不能省。纯比例控制在"yaw 积分成横向位移"这个
                    # 二阶系统里是无阻尼振荡 —— 仿真里 K=1.5 无阻尼时车会
                    # 从 +8cm 一路摆到 -8cm，实车上就是左右画龙蹭墙。
                    # e_yaw = 目标朝向 - 当前朝向，直通道下等于 -yaw，
                    # 所以 +wall_damp*e_yaw 正好等效于 -wall_damp*yaw，
                    # 和仿真里验证过的阻尼同号，与行驶方向无关。
                    w += d * gain * e_lat + a.wall_damp * e_yaw

                cmd = Twist()
                cmd.angular.z = max(-MAX_OMEGA, min(MAX_OMEGA, w))
                cmd.linear.x = d * speed * max(math.cos(phi), 0.2) * v_scale
                self.pub.publish(cmd)

                if time.time() - last_log > 1.0:
                    if e_lat is None:
                        lat_txt = "无侧向数据"
                    else:
                        lat_txt = ("墙偏 %+.0fcm 净距 %.0fcm"
                                   % (e_lat * 100, clr * 100))
                        if self.lat is not None:
                            lat_txt += " 横移%d/%d" % (self.lat_tries,
                                                       a.lat_tries)
                    rospy.loginfo(
                        "%s | 轨迹 %d/%d | 距目标 %.2fm | 偏角 %+.0f° "
                        "| %s | v=%.2f w=%+.2f | 前向 %.2fm",
                        tag, idx_now, n - 1, math.hypot(dx, dy),
                        math.degrees(phi), lat_txt,
                        cmd.linear.x, cmd.angular.z, near)
                    last_log = time.time()

                rate.sleep()
        finally:
            self._stop()
            rospy.loginfo("已停车。")

        return 0


# ---------------------------------------------------------------- 去起点
class GoToStart(object):
    """用 move_base 把车开到模板起点。

    这一步刻意交给 move_base，不用纯追踪：起点通常在别处，中途可能有
    障碍要绕，这些 move_base 比手写控制律强。到位后再切成纯追踪。
    """

    def __init__(self, args):
        self.args = args
        self.src = PoseSource('map')

    def _start_pose(self):
        with open(self.args.traj) as f:
            data = json.load(f)
        m = data.get('start_map')
        if not m:
            mp = data.get('points_map') or []
            m = mp[0] if mp else None
        return m

    def run(self):
        a = self.args
        try:
            g = self._start_pose()
        except Exception as e:
            rospy.logerr("读不了轨迹文件 %s: %s", a.traj, e)
            return 1
        if g is None:
            rospy.logerr("这个文件没有地图系起点（老格式）。"
                         "重新 record 一次，新版会同时存地图系。")
            return 1

        gx, gy, gyaw = g
        rospy.loginfo("模板起点 (%.2f, %.2f, %.0f°) [map]",
                      gx, gy, math.degrees(gyaw))

        cur = self.src.get()
        if cur is not None:
            dd = math.hypot(cur[0] - gx, cur[1] - gy)
            rospy.loginfo("当前 (%.2f, %.2f)，直线距起点 %.2f m",
                          cur[0], cur[1], dd)
            if dd <= a.goto_tol:
                rospy.loginfo("已在起点 %.2f m 内，不用导航", dd)
                return 0
        else:
            rospy.logwarn("拿不到 map -> base_link，跳过距离检查")

        if a.dry_run:
            rospy.loginfo("[dry-run] 会用 move_base 去 (%.2f, %.2f)", gx, gy)
            return 0

        import actionlib
        from actionlib_msgs.msg import GoalStatus
        from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

        ac = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        if not ac.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr("连不上 /move_base，导航没起？")
            return 1

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = gx
        goal.target_pose.pose.position.y = gy
        goal.target_pose.pose.orientation.z = math.sin(gyaw / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(gyaw / 2.0)
        ac.send_goal(goal)
        rospy.loginfo("目标已发给 move_base，等到达（最长 %.0f s）", a.goto_timeout)

        t0 = time.time()
        rate = rospy.Rate(2)
        while not rospy.is_shutdown():
            st = ac.get_state()
            if st == GoalStatus.SUCCEEDED:
                rospy.loginfo("已到起点，用时 %.1f s", time.time() - t0)
                rospy.sleep(1.0)      # 等车停稳、costmap 刷新
                return 0
            if st in (GoalStatus.ABORTED, GoalStatus.REJECTED,
                      GoalStatus.PREEMPTED, GoalStatus.LOST):
                rospy.logerr("move_base 没能到起点（状态 %d）。"
                             "可能起点落在障碍里，或通道口太窄 move_base 进不去。"
                             "这种情况下自己开到通道口再跑 forward。", st)
                return 1
            if time.time() - t0 > a.goto_timeout:
                rospy.logerr("等 %.0f s 还没到，取消目标。", a.goto_timeout)
                ac.cancel_goal()
                return 1
            cur = self.src.get()
            if cur is not None and time.time() - t0 > 2.0:
                rospy.loginfo("导航中... 距起点 %.2f m",
                              math.hypot(cur[0] - gx, cur[1] - gy))
            rate.sleep()
        return 1


# ---------------------------------------------------------------- 入口
def cmd_show(args):
    if not os.path.exists(args.traj):
        print("没有轨迹文件: %s" % args.traj)
        return 1
    with open(args.traj) as f:
        data = json.load(f)

    print("文件      : %s" % args.traj)
    print("记录时间  : %s" % data.get('created'))
    print("记录系    : %s" % data.get('frame'))

    blocks = [("记录系 %s" % data.get('frame'), data.get('points') or [])]
    mpts = data.get('points_map') or []
    if len(mpts) >= 2:
        blocks.append(("地图系模板 map", mpts))

    for title, pts in blocks:
        if len(pts) < 2:
            continue
        length = sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1))
        print("")
        print("[%s]" % title)
        print("  点数    : %d" % len(pts))
        print("  总长度  : %.2f m" % length)
        print("  起点    : (%.2f, %.2f, %.1f°)" %
              (pts[0][0], pts[0][1], math.degrees(pts[0][2])))
        print("  终点    : (%.2f, %.2f, %.1f°)" %
              (pts[-1][0], pts[-1][1], math.degrees(pts[-1][2])))
        if len(pts) >= 3:
            chord = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])
            if chord > 0.05:
                ux, uy = ((pts[-1][0] - pts[0][0]) / chord,
                          (pts[-1][1] - pts[0][1]) / chord)
                dev = max(abs((p[0] - pts[0][0]) * (-uy) +
                              (p[1] - pts[0][1]) * ux) for p in pts)
                print("  直线度  : 最大偏离弦线 %.1f cm，弯曲系数 %.3f %s" %
                      (dev * 100, length / chord,
                       "→ 贴线走" if dev <= 0.08 and length / chord <= 1.05
                       else "→ 有弯，按点跟踪"))

    print("")
    if len(mpts) >= 2:
        print("可复用：goto / forward / reverse / run 都能直接用这个文件")
    else:
        print("注意：没有地图系模板，只能当次上电内使用（--frame %s）"
              % data.get('frame'))
    return 0


def main():
    ap = argparse.ArgumentParser(
        description="录一段路径，以后自动开到起点、沿路径走、再倒回来")
    ap.add_argument('action',
                    choices=['record', 'goto', 'forward', 'reverse', 'run', 'show'],
                    help="record 记录 / goto 开到起点 / forward 正向走 / "
                         "reverse 倒回来 / run 先去起点再正向走 / show 查看")
    ap.add_argument('--name', default=None,
                    help="路径名，自动存成 ~/iqr/traj_<名字>.json，省得手打路径")
    ap.add_argument('--out', default=None, help="记录写到哪个文件")
    ap.add_argument('--traj', default=None, help="回放读哪个文件")
    ap.add_argument('--frame', default='odom', choices=['odom', 'map'],
                    help="控制闭环用的坐标系，默认 odom（文件带地图系模板时"
                         "会自动搬到这个系里）")
    ap.add_argument('--until-done', action='store_true',
                    help="record 时 move_base 目标完成就自动保存退出")
    ap.add_argument('--speed', type=float, default=0.18,
                    help="行驶速度 m/s（默认 0.18，倒车上限 %.2f，"
                         "正向上限 %.2f）" % (MAX_REVERSE_SPEED, MAX_FORWARD_SPEED))
    ap.add_argument('--k', type=float, default=1.2,
                    help="位置偏角增益（默认 1.2）")
    ap.add_argument('--k-yaw', type=float, default=0.5,
                    help="朝向误差增益（默认 0.5）")
    ap.add_argument('--lookahead', type=int, default=3,
                    help="前视距离，按点算（每点约 0.1m，默认 3 = 0.3m；"
                         "实际按弧长折算成米，点不等距时也不会变形）。"
                         "离线仿真: 0.3m 时横向误差 6.7cm, 0.5m 时 10.9cm, "
                         "0.8m 时 20cm；太短会放大传感器噪声")
    ap.add_argument('--stop-dist', type=float, default=0.10,
                    help="距终点多近算到达 m（默认 0.10）。这个值直接决定"
                         "\"倒回去停在离起点多远的地方\"：给 0.30 时车会在 "
                         "0.3m 外就报到位，看起来像没倒退完全。"
                         "mission.py 会显式传 0.10")
    ap.add_argument('--approach-dist', type=float, default=0.50,
                    help="距终点多少米开始线性减速 m（默认 0.50）。"
                         "不减速的话 0.18 m/s 到 0.10m 才断油门，刹车滑行"
                         "就能把到点精度吃掉一半")
    ap.add_argument('--max-gap', type=float, default=0.80,
                    help="当前位姿离轨迹超过这个距离就拒绝起步 m（默认 0.80）")
    ap.add_argument('--safe-dist', type=float, default=0.35,
                    help="行进方向的安全距离 m，低于它停车（默认 0.35）")
    ap.add_argument('--slow-dist', type=float, default=0.80,
                    help="行进方向的减速距离 m，低于它开始线性减速（默认 0.80）")
    ap.add_argument('--sector', type=float, default=35.0,
                    help="行进方向监护扇区半角 度（默认 35）")

    # ---- 去起点 ----
    n = ap.add_argument_group('goto 去起点')
    n.add_argument('--goto-tol', type=float, default=0.25,
                   help="已经在这个距离内就不导航了 m（默认 0.25）")
    n.add_argument('--goto-timeout', type=float, default=180.0,
                   help="等 move_base 到起点的超时 s（默认 180）")

    # ---- 窄通道（1m 通道必备）----
    g = ap.add_argument_group('窄通道闭环')
    g.add_argument('--half-width', type=float, default=0.40,
                   help="车身半宽 m（默认 0.40，ranger mini 车宽 0.8）")
    g.add_argument('--wall-sector', type=float, default=20.0,
                   help="侧向量墙的扇区半角 度（默认 20，即 ±90°±20°）")
    g.add_argument('--wall-gain', type=float, default=2.0,
                   help="居中增益，越大拉得越急（默认 2.0；"
                        "离线仿真 2.0 配阻尼 0.4 时从 ±8cm 偏移稳定回中）")
    g.add_argument('--wall-damp', type=float, default=0.4,
                   help="居中阻尼，抑制左右画龙（默认 0.4；"
                        "调到 0 会无阻尼振荡，别关）")
    g.add_argument('--clear-stop', type=float, default=0.02,
                   help="侧向净距低于此值急停 m（默认 0.02，"
                        "1m 通道居中时净距 0.10）")
    g.add_argument('--no-wall', action='store_true',
                   help="关闭侧向居中（通道没有墙时用）")

    # ---- 横移纠偏 ----
    L = ap.add_argument_group(
        '横移纠偏（PARALLEL 平移，只对通道有效）')
    L.add_argument('--no-lateral', action='store_true',
                   help="关闭横移纠偏，横向误差只由转向项处理（原行为）")
    L.add_argument('--lat-trigger', type=float, default=0.06,
                   help="横向偏差超过此值就停车横移一次 m（默认 0.06）")
    L.add_argument('--lat-tol', type=float, default=0.02,
                   help="单次横移的到位容差 m（默认 0.02）")
    L.add_argument('--lat-max', type=float, default=0.20,
                   help="单次横移量上限 m（默认 0.20，偏差再大也分几次挪）")
    L.add_argument('--lat-speed', type=float, default=0.12,
                   help="横移巡航速度 m/s（默认 0.12，上限 0.30）")
    L.add_argument('--lat-vx', type=float, default=0.001,
                   help="横移时保留的前向分量 m/s（默认 0.001）。驱动只看 "
                        "linear.y != 0 进 PARALLEL，linear.x 只要不是正好 0 "
                        "就行；给大了会把横移掰成斜走（0.01 配 0.12 是 85°，"
                        "0.001 配 0.12 是 89.5°）")
    L.add_argument('--lat-yaw-max', type=float, default=8.0,
                   help="车身与路径夹角超过此值不做横移，先摆正 度（默认 8）")
    L.add_argument('--lat-max-width', type=float, default=1.60,
                   help="左右墙距之和超过此值就认为不是通道，不做横移 m"
                        "（默认 1.60，防止在房间里硬往中线挪）")
    L.add_argument('--lat-clearance', type=float, default=0.03,
                   help="横移方向至少保留的净距 m（默认 0.03）")
    L.add_argument('--lat-cooldown', type=float, default=1.5,
                   help="两次横移之间最少间隔 s（默认 1.5，让激光刷新）")
    L.add_argument('--lat-tries', type=int, default=3,
                   help="同一处偏差最多连续纠几次，超了就放弃（默认 3）")
    L.add_argument('--lat-wall-scale', type=float, default=0.4,
                   help="启用横移后转向居中项的增益缩放（默认 0.4）。"
                        "横移吃大头，转向只负责别继续偏；给 1.0 会两边抢着"
                        "修正同一个误差而画龙")

    # ---- 直线回放 ----
    s = ap.add_argument_group('直线回放（录的是直线时用）')
    s.add_argument('--straight', default='auto', choices=['auto', 'on', 'off'],
                   help="把轨迹当直线走：auto=够直就贴线（默认），"
                        "on=强制贴线，off=按点纯追踪（老行为）")
    s.add_argument('--straight-tol', type=float, default=0.08,
                   help="轨迹点偏离首尾弦线超过这个值就不算直线 m（默认 0.08）")
    s.add_argument('--line-lookahead', type=float, default=0.60,
                   help="贴线走时的前视距离 m（默认 0.60）。太短会追着横向"
                        "偏差画弧，太长会切弯、到终点前就减速")

    # ---- 安全框 ----
    b = ap.add_argument_group('安全框避障')
    b.add_argument('--box-back', type=float, default=-1.20,
                   help="安全框后方范围 m（默认 -1.20；正向会自动镜像成 -0.60）")
    b.add_argument('--box-front', type=float, default=0.60,
                   help="安全框前方范围 m（默认 0.60；正向会自动镜像成 +1.20）")
    b.add_argument('--box-half', type=float, default=0.45,
                   help="安全框半宽 m（默认 0.45 = 车身 0.4 + 5cm 余量）")
    b.add_argument('--laser-x', type=float, default=0.3032,
                   help="激光相对 base_link 的前移量 m（默认 0.3032）")
    b.add_argument('--no-box', action='store_true',
                   help="关闭安全框检查（只剩行进方向扇区监护）")
    ap.add_argument('--scan-topic', default='/scan_full',
                    help="360° 激光话题（默认 /scan_full）")
    ap.add_argument('--force', action='store_true', help="跳过合理性检查")
    ap.add_argument('--dry-run', action='store_true', help="只算不动车")
    ap.add_argument('--no-delay', action='store_true', help="跳过倒计时")
    args = ap.parse_args()

    # --name 展开成 ~/iqr/traj_<名字>.json
    if args.name:
        p = os.path.join(IQD_DIR, 'traj_%s.json' % args.name)
        if args.out is None:
            args.out = p
        if args.traj is None:
            args.traj = p
    if args.out is None:
        args.out = DEFAULT_TRAJ
    if args.traj is None:
        args.traj = DEFAULT_TRAJ

    if args.slow_dist <= args.safe_dist:
        ap.error("--slow-dist (%.2f) 必须大于 --safe-dist (%.2f)，"
                 "否则减速曲线没有意义" % (args.slow_dist, args.safe_dist))

    if args.approach_dist <= args.stop_dist:
        ap.error("--approach-dist (%.2f) 必须大于 --stop-dist (%.2f)，"
                 "否则末段减速还没开始就已经判到点了"
                 % (args.approach_dist, args.stop_dist))

    if args.lat_tol >= args.lat_trigger:
        ap.error("--lat-tol (%.2f) 必须小于 --lat-trigger (%.2f)，"
                 "否则一触发就已经算到位，横移永远不动"
                 % (args.lat_tol, args.lat_trigger))
    if args.lat_max < args.lat_trigger:
        ap.error("--lat-max (%.2f) 不能小于 --lat-trigger (%.2f)"
                 % (args.lat_max, args.lat_trigger))
    if args.lat_vx <= 0 or args.lat_vx >= args.lat_speed:
        ap.error("--lat-vx (%.2f) 要大于 0 且小于 --lat-speed (%.2f)，"
                 "它只是触发 PARALLEL 的钥匙，不该参与横移"
                 % (args.lat_vx, args.lat_speed))

    if args.action == 'show':
        return cmd_show(args)

    rospy.init_node('retrace_%s' % args.action, anonymous=True)

    # Ctrl+C / kill 都要先存盘再走
    if args.action == 'record':
        def _sig(sig, frm):
            rospy.signal_shutdown('signal')
        signal.signal(signal.SIGTERM, _sig)

        node = Recorder(args)
        rospy.loginfo("记录节点启动")
        try:
            return node.run()
        except KeyboardInterrupt:
            node.save()
            return 0

    def _countdown(text):
        if args.no_delay or args.dry_run:
            return True
        print("")
        print("  %s" % text)
        print("  Ctrl+C 随时停")
        print("")
        try:
            for i in (3, 2, 1):
                print("  %d..." % i)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n已取消。")
            return False
        return True

    if args.action == 'goto':
        return GoToStart(args).run()

    if args.action == 'run':
        rc = GoToStart(args).run()
        if rc != 0:
            return rc
        if not _countdown("已到起点，接着沿路径开到终点"):
            return 0
        node = Retracer(args, direction=1)
        try:
            return node.run()
        except KeyboardInterrupt:
            print("\n中断，停车。")
            node._stop()
            return 0

    # forward / reverse：同一个控制律，方向取反
    d = 1 if args.action == 'forward' else -1
    if not _countdown("%s，速度 %.2f m/s（%s）"
                      % ("沿路径前进" if d > 0 else "沿原路倒车",
                         args.speed, "看车头" if d > 0 else "看车尾")):
        return 0

    node = Retracer(args, direction=d)
    try:
        return node.run()
    except KeyboardInterrupt:
        print("\n中断，停车。")
        node._stop()
        return 0


if __name__ == '__main__':
    sys.exit(main())
