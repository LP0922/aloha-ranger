#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
turn_around.py -- 导航运行时原地掉头（绕过 costmap 静态碰撞检测）

【背景】
move_base 的 global / local costmap 用 1.0x0.8m 的矩形 footprint（base_link 前方
0.6m、后方 0.4m、左右各 0.4m）加 0.6m 膨胀半径做碰撞检查。车在狭窄处想原地转身
时，DWA 判定"转起来会撞"，于是不给转、或者规划器直接放弃。

本脚本不去改地图、也不改规划器逻辑，而是：
  1. 取消 move_base 当前目标（避免它继续发 /cmd_vel 覆盖我们的指令）
  2. 把 global / local 两个 costmap 的 footprint 临时缩成一个点，
     膨胀层的 inflation_radius 设成 0，并关掉 global 的 static_layer
     （相当于认为车是个质点、地图上的墙也不管，哪儿都能转）
  3. 清一次 costmap，抹掉激光留下的历史障碍标记
  4. 直接往 /cmd_vel 发角速度，靠 /odom 的 yaw 反馈控制转过的角度，到位就停
  5. 恢复 footprint / 膨胀半径原值，再清一次 costmap，交还给 move_base

因为速度指令是直接发给底盘的，这一步不经过 move_base 的规划与碰撞检查，
所以物理上"无视"了静态碰撞检测。转完参数会恢复，导航行为不受影响。

【用法】
  python3 ~/turn_around.py                  # 逆时针掉头 180°
  python3 ~/turn_around.py -a -180          # 顺时针掉头 180°
  python3 ~/turn_around.py -a 90 -w 0.3     # 左转 90°，角速度 0.3 rad/s
  python3 ~/turn_around.py --keep-costmap   # 只转，不动 costmap 参数
  python3 ~/turn_around.py -a 180 -w 0.5 --no-delay   # 不等待，立刻开始

【前提】
  roscore + ranger 底盘节点 + move_base 都在跑，/odom 与 /cmd_vel 正常。
  ranger mini v2 底盘角速度硬上限 0.7853 rad/s，脚本会强制夹在 0.78 以内。

【安全】
  车身会真的转动，请确认周围无人员和线缆。脚本对 Ctrl+C 做了处理，
  中断时会立刻停车并恢复 costmap 参数。
"""

import argparse
import math
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty

# ranger mini v2 的角速度上限（见 ranger_params.hpp: max_angular_speed）
MAX_OMEGA = 0.78

# costmap 节点命名空间（与 navigation_4wd.launch 里 move_base 的内部结构对应）
COSTMAP_NS = ["/move_base/global_costmap", "/move_base/local_costmap"]

# 把矩形 footprint 缩成一个边长 2cm 的小方块，等价于"车是个质点"
POINT_FOOTPRINT = "[[0.01, 0.01], [-0.01, 0.01], [-0.01, -0.01], [0.01, -0.01]]"

# 膨胀层的 dynamic_reconfigure 节点名随 costmap_2d 版本略有差异，按顺序试探。
# 对应 param 里 plugins 的 {name: inflation}，通常是 "<costmap>/inflation"。
INFLATION_SUFFIXES = ["/inflation", "/inflation_layer", "/InflationLayer"]


def wrap_pi(a):
    """把角度归一化到 (-pi, pi]，用于处理 yaw 跨 ±180° 的跳变。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quaternion(q):
    """从四元数里取 yaw（只关心平面朝向）。"""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CostmapRelaxer(object):
    """临时放开 costmap 碰撞约束，用完恢复原值。"""

    def __init__(self):
        self.saved = []          # [(client, {原参数})]
        self.active = False

    def _set(self, ns, params):
        """对某个 dynamic_reconfigure 节点写入参数，返回 (client, 原配置)。"""
        from dynamic_reconfigure.client import Client
        cli = Client(ns, timeout=1.5)
        old = cli.get_configuration(timeout=1.5)
        cli.update_configuration(params)
        return cli, old

    def _set_inflation(self, ns, radius):
        """膨胀层节点名不固定，挨个试，连上哪个用哪个。"""
        last_err = None
        for suffix in INFLATION_SUFFIXES:
            try:
                cli, old = self._set(ns + suffix, {"inflation_radius": radius})
                return ns + suffix, cli, old
            except Exception as e:
                last_err = e
                continue
        raise last_err if last_err else RuntimeError("no inflation ns")

    def relax(self):
        """缩小 footprint + 膨胀半径归零。失败的部分跳过，不影响掉头本身。"""
        ok = 0
        for ns in COSTMAP_NS:
            # 1) Costmap2DROS 本体：改 footprint
            try:
                cli, old = self._set(ns, {"footprint": POINT_FOOTPRINT})
                self.saved.append((cli, {"footprint": old["footprint"]}))
                ok += 1
                rospy.loginfo("[costmap] %s footprint -> 质点", ns)
            except Exception as e:
                rospy.logwarn("[costmap] %s 改 footprint 失败: %s", ns, e)

            # 2) 膨胀层：半径归零（实测本机节点名为 <costmap>/inflation_layer）
            try:
                hit, cli, old = self._set_inflation(ns, 0.0)
                self.saved.append((cli, {
                    "inflation_radius": old["inflation_radius"],
                    "cost_scaling_factor": old["cost_scaling_factor"],
                }))
                ok += 1
                rospy.loginfo("[costmap] %s inflation_radius -> 0", hit)
            except Exception as e:
                rospy.logwarn("[costmap] %s 膨胀层未改成功: %s", ns, e)

        # 3) 静态层：只有 global 有（static_map: true 时自动加载），关掉它
        #    才能连"地图上标着是墙"的位置也敢转
        try:
            cli, old = self._set("/move_base/global_costmap/static_layer",
                                 {"enabled": False})
            self.saved.append((cli, {"enabled": old["enabled"]}))
            ok += 1
            rospy.loginfo("[costmap] global static_layer -> 关闭")
        except Exception as e:
            rospy.logwarn("[costmap] static_layer 未改成功: %s", e)

        self.active = ok > 0
        if not self.active:
            rospy.logwarn("[costmap] 没有一个代价地图被改成功，"
                          "可能导航没启动；继续执行，靠直接发 cmd_vel 掉头。")
        return self.active

    def clear(self):
        """清空代价地图，抹掉激光打上的历史障碍。"""
        try:
            rospy.wait_for_service("/move_base/clear_costmaps", timeout=2.0)
            rospy.ServiceProxy("/move_base/clear_costmaps", Empty)()
            rospy.loginfo("[costmap] 已清空代价地图")
        except Exception as e:
            rospy.logwarn("[costmap] 清空失败（不影响掉头）: %s", e)

    def restore(self):
        """恢复原参数。"""
        if not self.active:
            return
        for cli, params in reversed(self.saved):
            try:
                cli.update_configuration(params)
            except Exception as e:
                rospy.logwarn("[costmap] 恢复参数失败: %s", e)
        rospy.loginfo("[costmap] 参数已恢复原值")


class TurnAround(object):

    def __init__(self, target_deg, omega, keep_costmap):
        self.target = math.radians(abs(target_deg))
        # 角速度符号跟随目标角度方向；负角度 = 顺时针
        sign = -1.0 if target_deg < 0 else 1.0
        self.omega = min(abs(omega), MAX_OMEGA) * sign
        self.keep_costmap = keep_costmap

        self.rotated = 0.0       # 已转过的角度（带符号，实时累计）
        self.last_yaw = None
        self.odom_ok = False

        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.sub = rospy.Subscriber("/odom", Odometry, self._on_odom)
        self.relaxer = CostmapRelaxer()

    # ---------- 回调 ----------
    def _on_odom(self, msg):
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.last_yaw is None:
            self.last_yaw = yaw
            return
        self.rotated += wrap_pi(yaw - self.last_yaw)
        self.last_yaw = yaw
        self.odom_ok = True

    # ---------- 动作 ----------
    def _cancel_goal(self):
        """取消 move_base 正在执行的目标，防止它继续往 /cmd_vel 发指令。"""
        try:
            import actionlib
            from move_base_msgs.msg import MoveBaseAction
            ac = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
            if ac.wait_for_server(rospy.Duration(2.0)):
                ac.cancel_all_goals()
                rospy.loginfo("[move_base] 已取消当前导航目标")
                time.sleep(0.4)
            else:
                rospy.loginfo("[move_base] 未发现 move_base 服务，跳过取消")
        except Exception as e:
            rospy.logwarn("[move_base] 取消失败（不影响掉头）: %s", e)

    def _stop(self):
        """连续发几帧零速，确保底盘真的收到停车指令。"""
        zero = Twist()
        for _ in range(6):
            self.pub.publish(zero)
            time.sleep(0.03)

    def _spin(self):
        """按 odom 反馈把车转到目标角度。"""
        rate = rospy.Rate(20)
        cmd = Twist()
        cmd.angular.z = self.omega

        # 超时保护：理论耗时 * 2 + 5 秒
        timeout = abs(self.target / self.omega) * 2.0 + 5.0
        t0 = time.time()

        rospy.loginfo("开始掉头: 目标 %.1f°, 角速度 %.2f rad/s",
                      math.degrees(self.target), self.omega)

        while not rospy.is_shutdown():
            if time.time() - t0 > timeout:
                rospy.logwarn("超过 %.1fs 仍未到位，停止。已转 %.1f°",
                              timeout, math.degrees(self.rotated))
                break

            if abs(self.rotated) >= self.target:
                break

            self.pub.publish(cmd)
            rate.sleep()

        self._stop()
        rospy.loginfo("掉头完成: 实际转过 %.1f°（目标 %.1f°）",
                      math.degrees(self.rotated), math.degrees(self.target))

    def run(self):
        # 等 odom，确认底盘在发布数据
        t0 = time.time()
        while not self.odom_ok and time.time() - t0 < 5.0 and not rospy.is_shutdown():
            rospy.sleep(0.1)
        if not self.odom_ok:
            rospy.logerr("5 秒内没收到 /odom，底盘节点没起或话题不对，退出。")
            return 1

        self._cancel_goal()

        if not self.keep_costmap:
            self.relaxer.relax()
            self.relaxer.clear()

        try:
            self._spin()
        finally:
            self._stop()
            if not self.keep_costmap:
                self.relaxer.restore()
                self.relaxer.clear()
        return 0


def main():
    ap = argparse.ArgumentParser(
        description="导航运行时原地掉头，绕过 costmap 静态碰撞检测")
    ap.add_argument("-a", "--angle", type=float, default=180.0,
                    help="转角，单位度；负数表示顺时针（默认 180）")
    ap.add_argument("-w", "--omega", type=float, default=0.4,
                    help="角速度 rad/s，上限 %.2f（默认 0.4）" % MAX_OMEGA)
    ap.add_argument("--keep-costmap", action="store_true",
                    help="不修改 costmap 参数，只发速度指令")
    ap.add_argument("--no-delay", action="store_true",
                    help="跳过 2 秒启动倒计时")
    args = ap.parse_args()

    if abs(args.omega) < 0.05:
        print("角速度太小了（< 0.05 rad/s），底盘可能不动。")
        return 2

    rospy.init_node("turn_around", anonymous=True)

    if not args.no_delay:
        print("")
        print("  即将原地掉头 %.0f°，角速度 %.2f rad/s" %
              (args.angle, min(abs(args.omega), MAX_OMEGA)))
        print("  确认车身周围 1 米内无人、无线缆！按 Ctrl+C 可中止")
        print("")
        try:
            for i in (3, 2, 1):
                print("  %d..." % i)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\n已取消。")
            return 0

    node = TurnAround(args.angle, args.omega, args.keep_costmap)
    try:
        return node.run()
    except KeyboardInterrupt:
        print("\n中断，停车。")
        node._stop()
        if not args.keep_costmap:
            node.relaxer.restore()
        return 0


if __name__ == "__main__":
    sys.exit(main())
