#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""键盘遥控 —— 建图推车用，不依赖 teleop_twist_keyboard。

机器人上没装那个包，apt 装又要密码，这里直接读终端按键发 /cmd_vel。

    w / s    前进 / 后退
    a / d    左转 / 右转（边走边转）
    q / e    原地左转 / 右转
    空格     立即停
    Ctrl+C   退出（退出前会发一次停车）

松手就停：终端读键是"按一下来一个字符"，不会连发，所以用"最后一次按键
时间 + 超时"来判断。默认 0.35 秒没动静就归零，防止按完键车一直跑。

用法：
    python3 ~/iqr/teleop.py             # 默认 0.15 m/s、0.5 rad/s
    python3 ~/iqr/teleop.py --speed 0.10
"""

import argparse
import select
import sys
import time
import termios
import tty

import rospy
from geometry_msgs.msg import Twist


def read_key(timeout):
    """非阻塞读一个字符，超时返回 None。"""
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    if not r:
        return None
    return sys.stdin.read(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.15,
                    help="线速度 m/s（默认 0.15，建图别超过 0.25）")
    ap.add_argument('--turn', type=float, default=0.5,
                    help="角速度 rad/s（默认 0.5）")
    ap.add_argument('--hold', type=float, default=0.35,
                    help="多少秒没按键就停车（默认 0.35）")
    a = ap.parse_args()

    rospy.init_node('keyboard_teleop', anonymous=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rospy.sleep(0.5)

    def send(vx, wz):
        t = Twist()
        t.linear.x = vx
        t.angular.z = wz
        pub.publish(t)

    print("")
    print("  w/s 前后   a/d 边走边转   q/e 原地转   空格 停   Ctrl+C 退出")
    print("  速度 %.2f m/s，转向 %.2f rad/s，松手 %.2f 秒自动停"
          % (a.speed, a.turn, a.hold))
    print("")

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    vx, wz = 0.0, 0.0
    last_key = 0.0
    try:
        tty.setcbreak(fd)
        send(0.0, 0.0)
        while not rospy.is_shutdown():
            ch = read_key(0.05)
            now = time.time()
            if ch is not None:
                if ch == 'w':
                    vx, wz = a.speed, 0.0
                elif ch == 's':
                    vx, wz = -a.speed, 0.0
                elif ch == 'a':
                    vx, wz = a.speed * 0.6, a.turn
                elif ch == 'd':
                    vx, wz = a.speed * 0.6, -a.turn
                elif ch == 'q':
                    vx, wz = 0.0, a.turn
                elif ch == 'e':
                    vx, wz = 0.0, -a.turn
                elif ch == ' ':
                    vx, wz = 0.0, 0.0
                elif ch == '\x03':          # Ctrl+C
                    break
                else:
                    continue
                last_key = now
                send(vx, wz)
                continue
            # 没按键就按超时归零，避免车一直跑
            if (vx or wz) and now - last_key > a.hold:
                vx, wz = 0.0, 0.0
                send(0.0, 0.0)
    finally:
        for _ in range(3):
            send(0.0, 0.0)
            time.sleep(0.05)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print("\n已停车，退出。")


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
