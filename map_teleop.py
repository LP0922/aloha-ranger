#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_teleop.py —— 建图用的键盘遥控（不依赖任何 ROS 遥控包）

只做一件事：读键盘，发 /cmd_vel。四轮四转支持横移。

  w / s      前进 / 后退        （0.15 m/s，建图速度）
  a / d      左转 / 右转        （0.25 rad/s）
  q / e      左横移 / 右横移    （四轮四转 PARALLEL，0.12 m/s）
  空格       立刻停
  + / -      加速 / 减速（前进档，0.05 ~ 0.40）
  x          退出（先停车）

安全设计：
  · 单手操作 —— 每按一次走一小段就停（默认 0.5s），松手不会一直冲。
  · 看门狗 —— 0.6s 内没新按键自动归零，ssh 断了车也会停。
  · 退出/异常一定发零速（finally 里补发 5 帧）。

用法（必须在下图能看到 rviz 的那台机器上开终端，或者 ssh 上去也行）：
  source /opt/ros/noetic/setup.bash && source ~/agilex_ws/devel/setup.bash
  python3 ~/iqr/map_teleop.py
"""
from __future__ import print_function

import os
import sys
import termios
import tty
import select
import time

import rospy
from geometry_msgs.msg import Twist

V_FWD = 0.15        # m/s
V_SHIFT = 0.12      # m/s 横移
W_TURN = 0.25       # rad/s
HOLD = 0.5          # 一次按键走多久（秒）
WATCHDOG = 0.6      # 超过这么久没按键就停

HELP = __doc__


def read_key(timeout):
    """非阻塞读一个字符，超时返回 None。"""
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    if not r:
        return None
    return sys.stdin.read(1)


def main():
    dry = '--dry' in sys.argv
    rospy.init_node('map_teleop', anonymous=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    if dry:
        print('[dry] 只演示按键，不真发 /cmd_vel（车不会动）')

    if not sys.stdin.isatty():
        print('[!!] 这里不是交互终端，读不到键盘。')
        print('     请在能敲字的终端里跑（ssh 上去可以，但别放进 tmux 后台）。')
        return 1

    rate = rospy.Rate(20)
    old = termios.tcgetattr(sys.stdin)
    v_fwd = V_FWD
    print(HELP)
    print('  当前前进速度 %.2f m/s\n' % v_fwd)

    last_key_t = 0.0     # 最后一次有效按键
    cur = (0.0, 0.0, 0.0)  # (vx, vy, wz)

    def send(vx, vy, wz):
        if dry:
            print('\r  [dry] vx=%+.2f vy=%+.2f wz=%+.2f%s'
                  % (vx, vy, wz, ' ' * 12), end='')
            sys.stdout.flush()
            return
        m = Twist()
        m.linear.x = vx
        m.linear.y = vy
        m.angular.z = wz
        pub.publish(m)

    try:
        tty.setcbreak(sys.stdin.fileno())
        while not rospy.is_shutdown():
            k = read_key(0.05)
            if k is None:
                # 看门狗：按键过期就停车
                if cur != (0.0, 0.0, 0.0) and time.time() - last_key_t > WATCHDOG:
                    cur = (0.0, 0.0, 0.0)
                    send(0, 0, 0)
                    print('\r  [停] 按键超时%s' % ' ' * 20, end='')
                    sys.stdout.flush()
                rate.sleep()
                continue

            k = k.lower()
            if k in ('\x03', 'x'):     # Ctrl+C 或 x
                break
            if k == ' ':
                cur = (0.0, 0.0, 0.0)
                send(0, 0, 0)
                print('\r  停%s' % ' ' * 40, end='')
                last_key_t = time.time()
                sys.stdout.flush()
                continue
            if k == '+':
                v_fwd = min(0.40, v_fwd + 0.05)
                print('\r  前进速度 %.2f m/s%s' % (v_fwd, ' ' * 20), end='')
                sys.stdout.flush()
                continue
            if k == '-':
                v_fwd = max(0.05, v_fwd - 0.05)
                print('\r  前进速度 %.2f m/s%s' % (v_fwd, ' ' * 20), end='')
                sys.stdout.flush()
                continue

            table = {
                'w': (v_fwd, 0.0, 0.0, '前进'),
                's': (-v_fwd, 0.0, 0.0, '后退'),
                'a': (0.0, 0.0, W_TURN, '左转'),
                'd': (0.0, 0.0, -W_TURN, '右转'),
                'q': (0.0, V_SHIFT, 0.0, '左横移'),
                'e': (0.0, -V_SHIFT, 0.0, '右横移'),
            }
            if k not in table:
                continue
            vx, vy, wz, name = table[k]
            cur = (vx, vy, wz)
            last_key_t = time.time()
            # 一次按键走 HOLD 秒，然后停
            t_end = time.time() + HOLD
            while time.time() < t_end and not rospy.is_shutdown():
                send(vx, vy, wz)
                rate.sleep()
            cur = (0.0, 0.0, 0.0)
            send(0, 0, 0)
            print('\r  %s%s' % (name, ' ' * 40), end='')
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        for _ in range(5):
            send(0, 0, 0)
            time.sleep(0.05)
        print('\n已停，退出。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
