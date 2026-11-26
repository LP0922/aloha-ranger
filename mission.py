#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mission.py —— 多段往返 + 平移的任务编排器，兼地图选点工具。

用途
----
把「导航直线去 -> 沿原路倒车回 -> 平移到下一个起点」这种循环，
写成一份可复用的任务文件，一条命令跑完。

四个子命令
----------
    pick       在 rviz 里点两个点，生成一段「去 + 倒车回」
    pick-shift 在 rviz 里点一个点，生成一段「平移过去」
    show       打印任务序列
    run        执行整个任务

正交模式（直行 / 后退 / 横移）
------------------------------
上面的 pick 走 move_base，路径是斜的，车会跟着拐。要"正正方方"就用这一组：

    pick-axis       点两点定义道路正方向（A -> B 的方向就是轴向）
    pick-rect       点三点生成一段「往返换道」：A 起点、B 折返点、C 横移目标
    pick-sweep      只点一次 A，之后无限点下去，自动串成「扫道」多段
    pick-rect-shift 点一点生成「纯横移」：只走垂直于轴向的那一段

扫道（pick-sweep）是最常用的：点位想加多少加多少，段数没有上限。

    点 A、B、C   -> 第 1 段：A 直行到 B、倒回 A、横移到 C
    点 D、E      -> 第 2 段：C 直行到 D、倒回 C、横移到 E
    点 F、G      -> 第 3 段：E 直行到 F、倒回 E、横移到 G   ...一直下去

段与段之间不用重点起点，上一段的落点就是下一段的 A。

一段「往返换道」由三个动作组成：

    A ──① 直行 u──> B
    ↑                │
    └──② 倒车 u──────┘
    │
    └──③ 横移 v──> C

    先直行到 B，再沿原路倒回 A，最后从 A 横移一个通道宽到 C。
    车停在 C，车头朝向从头到尾不变。三段串起来就是
    「直行 -> 后退 -> 横移」的循环，下一段接着从 C 走，反复扫道。

三段各走各的：
    ① A->B   闭环直行（默认）。车头锁轴向，横向偏差 + 航向偏差一起闭环，
             颠簸造成的轻微左右歪会被自己扳回来。加 --nav 改成 move_base 导航
    ② B->A   倒车，倒的距离取①实际走了多远，停早停晚都回得到 A
    ③ A->C   横移，PARALLEL 舵角 89°，纯侧移

① 的反馈取 map 位姿（scan_loc 的配准结果），不取 odom —— 颠簸时四轮打滑
会让 odom 说谎，拿它做反馈会越纠越偏（详见文件里 STRAIGHT_FB_TIMEOUT 的说明）。

执行时车头始终锁在轴向上，只给 0.12 rad/s 以内的小修正（约 6.9°/s），
横向偏差靠"慢慢拉回"收敛，不会甩头。起步歪超过 12° 会直接报错让你摆车。
全程只有 0/90/180 三种行驶方向，掉头靠倒车，不靠转头。

任务文件
--------
    ~/iqr/mission_<name>.json
    {
      "name": "m1",
      "axis": {"deg": -90.0, "a": [x, y], "b": [x, y]},
      "steps": [
        {"type": "nav_round", "traj": "m1_s1",
         "start": [x, y, yaw_rad], "end": [x, y, yaw_rad]},
        {"type": "rect_round", "start": [x, y], "end": [x, y],
         "to": [x, y], "stop": [x, y]},
        {"type": "shift", "to": [x, y]},
        {"type": "rect_shift", "to": [x, y]}
      ]
    }

    rect_round 里 start 是 A（车现在的位置），end 是 B（直行到哪），
    to 是 C（横移到哪）；stop 只是缓存的落点，等于 A 平移一个横移量。
    B 只决定走多远（取它在轴上的投影），C 决定换到哪条通道。

坐标系
------
任务文件里所有点都存 **map 系绝对坐标**。这样即使这次车的起始位置偏了
几厘米，平移段仍然是「去地图上那个点」，而不是「相对走 52 厘米」，
误差不会一轮一轮攒起来。

依赖
----
    retrace.py 负责 record / reverse（用 subprocess 调，不改它的代码）
    需要先 source ROS 环境，和平时跑 retrace.py 一样

作者备注
--------
平移 90° 是能做到的：驱动只看 linear.y != 0 就进 PARALLEL，舵角上限
max_steer_angle_parallel = 1.570 rad = 89.95°，和 linear.x 无关（linear.x
只参与 atan(vy/vx) 算舵角）。所以正侧移落在 89.93°，1.8m 只多走 0.2cm。
旧版本在脚本里写死了 82°，那 25cm 的纵向多余是自己造成的。
"""

import argparse
import json
import math
import os
import socket
import subprocess
import threading
import sys
import time

try:
    import rospy
    import tf2_ros
    from actionlib_msgs.msg import GoalID
    from geometry_msgs.msg import Point, PointStamped, Twist
    from nav_msgs.srv import GetPlan, GetPlanRequest
    from sensor_msgs.msg import LaserScan
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:
    rospy = None
    tf2_ros = None
    Point = None
    PointStamped = None
    Twist = None
    LaserScan = None
    GoalID = None
    Marker = None
    MarkerArray = None
    GetPlan = None
    GetPlanRequest = None

HERE = os.path.dirname(os.path.abspath(__file__))
RETRACE = os.path.join(HERE, 'retrace.py')
MISSION_DIR = os.path.expanduser('~/iqr')

# 急停开关。命令行没人置位它，只有网页端（webui.py）的「急停」按钮会 set。
# 所有运动循环每轮都查一次，置位后 1 个控制周期内就停下。
STOP = threading.Event()

# 平移参数
SHIFT_SPEED = 0.16          # 巡航速度 m/s
SHIFT_SLOW = 0.06           # 近段速度
SHIFT_CREEP = 0.04          # 最后 10cm 的爬行速度
SHIFT_TOL = 0.03            # 到位容差 m（用户接受"附近"）
SHIFT_VX_MIN = 0.0002       # 只防 vx 正好为 0；PARALLEL 只看 linear.y != 0
SHIFT_YAW_MAX = 8.0         # 朝向偏超过这个角度就判失败（度）
SHIFT_YAW_WARN = 3.0        # 超过这个角度打一条警告（位置仍然准，见 alpha 补偿）
SHIFT_CLR_MIN = 0.75        # 运动方向净距小于这个值就停（见 SCAN_BLIND）
# 横移时车头一旦歪了，实际轨迹就跟着歪：歪 3° 走 1.8m 侧向会带出 9cm 纵向
# 位移（正侧移的舵角是 89.93°，对朝向误差没有一丁点容忍）。PARALLEL 模式下
# 驱动只收 (speed, steer)，**angular.z 被直接忽略**（ranger_messenger.cpp
# TwistCmdCallback 的 PARALLEL 分支只调 SetMotionCommand(vel, steer)），
# 所以没法"边平移边转"。能做的是两件纯软件的事：
#   1) 把指令方向减去车头偏差（等效于盯着起始车头系走，见 alpha 补偿）
#   2) 把垂直方向的偏差 perp 反馈进指令方向，让它自己拐回去
SHIFT_PERP_K = 0.85         # 垂直偏差 -> 方向修正角 的增益
SHIFT_PERP_MAX = math.radians(12.0)   # 方向修正角上限（再多就斜着走了）
SHIFT_PERP_TOL = 0.015      # 垂直偏差小于这个就算横移走正了（m）
SHIFT_PERP_MIN_REM = 0.40   # 只剩这么点时不再纠垂直偏差（没路可拐了）

# ---- 横移"主动斜走"（2026-11-23 16:00 用户思路）----
# 正侧移硬发 90° 时，vx 只剩 SHIFT_VX_MIN = 0.2mm/s 的假值，舵角恒被驱动
# 裁在 89.95°。两个后果：
#   · 闭环想往 90.x° 修 perp 的那一侧零自由度（顶死的死锁，见 run() 里
#     到位判据那段注释）
#   · 驱动内部 atan2(vy/vx) 也被裁，实际方向和速度都带量化误差，走出的
#     直线度全靠打滑运气
# 既然 PARALLEL 本来就走不出纯 90°，就按"斜的"来规划：主动走 90°-SKEW，
# 把 vx 变成真实可执行的纵向速度（3° 时 8.4mm/s），舵角离上限留 3° 余量。
# 代价是每米固定带出 tan(3°)=5.2cm 纵向位移 —— 但这是**几何预算**，不是
# 随机漂移：每段末 _mid_fix 摆正车头时顺带把这 3.6cm 走掉（_mid_perp 解
# 出来本来就是"前后 S + 侧向 L"，纯横向目标时 S 就是它）。
# 所以这里的原则是：预算内的斜不算错，超出预算的才停。
#
# 3° 是下限附近：单段 0.70m 车头会漂 0.70x2.6 = 1.8°，带宽必须大于它才
# 有意义（否则 dyaw 一样溢出、等于没改）。3° 给出 1.65 倍余量，再小就贴着
# 边了。要彻底不要斜走就把 SHIFT_SKEW 设 0，回到老行为（一行开关）。
#
# 2026-11-23 16:08 用户决定：不用了，设 0 回到纯 90°。机制留在代码里是因为
# 它解决的是真问题（下面那段推导成立），将来窄通道不紧张时可以一行打开。
# 0 时自动退化的路径：theta_go=theta、perp_free=0、实时 perp 闭环恢复、
# _clear_ahead 只查 theta，和老版本逐字等价。
SHIFT_SKEW = 0.0            # 正侧移相对 90° 主动偏开的角度（度），0 = 老行为
SHIFT_SKEW_TRIG = 0.15      # |cos(theta)| 小于这个才当"正侧移"处理（≈81.4°）


# ---- 长距离横移的中途修正（2026-11-23 15:05 实车加）----
# 2.35m 那次横移到中途车头歪到 8° 直接中止、y 漂了 20cm。PARALLEL 是四轮
# 横滚，四组轮子不可能完全同步，走得越远车头歪得越多；而侧移时 odom 的
# yaw 本身就是崩的，闭环里根本看不出来。一路歪着走完再补，要补的角度和
# 距离都太大（Rotator 上限才 12°），所以改成分段：每走 SHIFT_SEG 停一下，
# 摆正车头 + 前后挪一点把 y 拉回线上，再接着横移 —— 和现场手动操作一样。
#
# 2026-11-23 16:08 用户反馈"一次横移调了 4 次，要压到一两次"：
# 原来的 0.70m / 2.0° / 3cm 是按"能修就修"设的，太密 —— 3.3m 要停 4 次，
# 每次停车修正约 2 秒（停稳 0.25 + 摆正 0.5 + 挪 0.4 + 采样 0.5），光修正
# 就 8 秒。放宽到 1.3m / 4.5° / 10cm 之后：
#     1.8m  2 次 -> 1 次（14.7s -> 12.9s），落点 -0.7cm
#     2.35m 3 次 -> 1 次（20.0s -> 16.4s），落点 -2.8cm
#     3.3m  4 次 -> 2 次（27.7s -> 24.1s），落点 -1.4cm
#     4.0m  5 次 -> 2 次  落点 -5.0cm（收尾 _shift_fix 还会再补）
# 上限卡在 1.3m 而不是更松：SHIFT_YAW_MAX=8° 是中止线，1.3m 按 2.6°/m 漂
# 3.4°，4.5° 阈值留 1.1° 余量，离中止线还有 4.6°。试过 1.6m/5°/12cm，
# 1.8m 和 3.3m 只剩 0~1 次停车，但落点掉到 -7cm —— 段太长、最后那段没机会
# 修正，钱省在了精度上，不要。
SHIFT_SEG = 1.30            # 每段横移长度 m
SHIFT_SEG_MIN = 0.25        # 剩余不足这个就不分段了，直接走完
SHIFT_MID_YAW = 4.5         # 中途车头歪超过这个角度就停（度）
SHIFT_MID_PERP = 0.100      # 中途 y 偏超过这个距离就停（m）
SHIFT_MID_STEP = 0.12       # 中途单次前后/侧向微调上限（m）
SHIFT_MID_TRIES = 2         # 一次中途修正最多微调几轮

NAV_TIMEOUT = 180.0         # 单段导航超时 s
GOTO_TOL = 0.30             # 距起点超过这个值就先导航过去

# ---- 导航"到了"的判据（move_base 说成功 ≠ 到点）----
# base_local_planner_params.yaml 里 xy_goal_tolerance 原来是 0.25、yaw 0.1
# （5.7°），move_base 只要进这个圈就报 SUCCEEDED。2026-11-23 16:26 实车：
#     [A->B] 结果: state=3 成功
#     到 B：沿轴 1.35m（计划 1.57m，差 -0.22m）
# 也就是报成功时离 B 还有 21.7cm，用户看到的就是"离 B 点很远就停下了"。
# 参数已收紧到 xy 0.08 / yaw 0.05；这里再用自研补一刀，双保险 —— 参数是
# 改 yaml 要重启 launch，代码这层不依赖重启。
NAV_FIX_TOL = 0.05          # 沿轴/侧向残差超过这个才补（5cm）
NAV_FIX_MAX = 0.35          # 残差超过这个不补：不是容差问题，是规划缩点或点位错

# 导航目标可达性：B 点常常点在墙/货架边上，落进膨胀区里全局规划器就"无解"，
# 这时沿轴向往回缩一点再试，缩到能规划通为止（倒车距离按实际位移算，不受影响）。
NAV_GOAL_BACKOFF = 0.15     # 每次往回缩 m
NAV_GOAL_BACKOFF_MAX = 1.20 # 最多缩这么多，再多就是点位真有问题

# 倒车到点精度
# 0.30 是 retrace.py 的默认值，那是给"手动倒车回个大范围"用的；
# 在 mission 里倒车必须真的回到上一段的起点，否则接着平移的起点就偏了
# 30cm，人会以为"还没退回来就动了"。收紧到 0.10，配合末段减速够用。
REVERSE_STOP_DIST = 0.10
REVERSE_APPROACH = 0.50     # 最后 0.5m 开始线性减速

# ---------------- 正交模式（直行 / 后退 / 横移）----------------
# 三种基本动作，车头方向全程锁在"道路轴向"上，只做小幅修正：
#   直行  straight(+u)   后退 straight(-u)   横移 shift(0, ±v)
# 大幅摆动是禁止的：直行里的 angular.z 上限只有 0.15 rad/s，
# 起步时车头歪太多（> AXIS_ALIGN_MAX）直接报错让你摆车，不自动甩。
STRAIGHT_SPEED = 0.16       # 直行巡航速度
STRAIGHT_SLOW = 0.06        # 剩 25cm 时的速度
STRAIGHT_CREEP = 0.03       # 剩 8cm 时的爬行速度
STRAIGHT_TOL = 0.02         # 沿轴到位容差 m
# 激光近处有个盲区：pointcloud_to_laserscan 的 range_min=0.60（设高是为了
# 全周扫描时把车体自身滤掉 —— 0.30~0.55m 那一圈全是"假墙"）。
# ranges 里根本不存在小于 0.6 的有限值，所以任何小于 0.6 的阈值都是死代码：
# 这里原来写 0.30 / 0.35，看着有保险，其实永远不会触发。
#
# 阈值按"base_link 原点（车体中心）到障碍的距离"算，车头在中心前约 0.5m，
# 所以 0.75 意味着车头前 0.25m 才停 —— 0.16m/s 下留 1.5 秒，够刹。
# 取 0.65 的话余量只剩 0.15m，而盲区边界正好也是 0.6，窗口太窄容易漏。
SCAN_BLIND = 0.60
STRAIGHT_SAFE = 0.75        # 行进方向净距小于这个值就停（激光保险）
# 0.12 的带宽太低：算一笔账 —— 按 1.5cm/m 的固有漂移（舵角误差 + 打滑），
# 0.16m/s 下每秒漂 2.4mm；而 W_MAX=0.12 时稳态转头角只有 0.12/2.6 = 2.6°，
# 横向闭合速率 0.16*sin2.6° = 7.3mm/s，净收敛 4.9mm/s。修掉 3cm 要走 1m，
# 1.8m 的段只能修掉 1cm —— 现场看到的就是"一路都是斜的，到终点还差一点"。
# 抬到 0.20（≈11.5°/s）后闭合速率翻倍，修 3cm 只要 45cm，仍然远小于"甩头"。
STRAIGHT_W_MAX = 0.20       # 直行中允许的最大角速度 rad/s
STRAIGHT_LAT_K = 0.60       # 横向偏差 -> 期望转头角 的增益（大了会摆）
STRAIGHT_YAW_K = 3.00       # 期望转头角 -> 角速度 的增益（ζ=√KYAW/(2√KLAT)=1.12）
# 纯 Stanley 会在低速大偏差时要求 30° 以上的转头角，看起来就是"大幅摆动"。
# 把横向修正引起的转头角限制在 6° 以内：同样 8cm 偏差，走 1.5m 就能收敛完，
# 但车头永远不会为了纠偏而甩出去。
STRAIGHT_HEAD_MAX = math.radians(6.0)

# ---- 纠偏角的分母不能用当前速度 ----
# 原来写 atan2(K*lat, max(v, 0.05))，而 along() 在剩 25cm 时把速度从 0.16
# 降到 0.06、剩 8cm 降到 0.03。速度一降，同样 1.5cm 横偏算出的纠偏角就从
# 3.2° 跳到 8.5°（撞 6° 上限），角速度指令跟着从 0.17 撞到 0.20 —— 车猛往
# 一侧摆，横偏过零再摆回来。这就是"快到终点反复左右调整"的根：不是控不住，
# 是**减速把纠偏量放大了**，越靠近终点越凶。
# 分母固定成参考速度后，纠偏角只由横偏决定，减速不再扰动它。
STRAIGHT_V_REF = 0.12

# 收尾松手距离。现在改成"限制允许的修正角上限"（见 along 里的 cap），
# 而不是把修正量整体乘小 —— 乘小会把本来很小的修正也一起缩小，最后几厘米
# 彻底不修、横偏冻住，于是又回到"到点差 2~3cm 再补位、看着反复扭"。
# 0.30 覆盖整个减速区（0.25 / 0.08 两档都在里面）。
STRAIGHT_HEAD_TAPER = 0.30
STRAIGHT_TAPER_FLOOR = 0.0      # 修正角上限线性收到 0

# 末端把角速度上限也收窄：最终 10cm 里不需要 0.20 rad/s（11.5°/s）的余量，
# 有那么多余量它就用来摆了。0.10 仍然够修 5° 的航向偏差，只是不再甩。
STRAIGHT_W_END = 0.10

# 角速度输出死区。scan_loc 的航向配准抖动约 0.33°（1σ），乘 YAW_K=3 就是
# 0.017 rad/s 的常驻噪声，末端会一直"嗡"着。低于 0.03（≈0.57° 航向）直接
# 给 0，真需要修的时候（>1°）照常输出。
# 注意这是**输出侧**死区，和以前试过的"横偏死区"不同：那个是在量测上挖洞，
# 会让指令在死区边界从 0 突跳到 2.6°，叠加低通滞后就起振。这里只是在最后
# 决定发不发，不看量测，不会卡在边界上。
STRAIGHT_W_DEAD = 0.030

# 收尾横向达标线：直行到位后横向偏差若还大于这个值，说明这一段是斜着
# 走完的（带宽没吃完），由 static_nav 用一次横移补掉，而不是再直行一次。
# 改了收尾策略后末端横偏稳定在 1.2cm 上下，线画在 2cm，别每段都报一条警告。
STRAIGHT_LAT_OK = 0.020

# 另一个摇摆来源是高频"碎晃"：odom / tf 的 yaw 噪声被直接乘进舵角。
# 用一阶低通挡在舵角之前就够了。0.45 → 0.35：末端本来就慢，多 30% 的
# 滞后换一截更干净的舵角，实测（t_end_osc.py）角速度 rms 再降一成。
#
# 别在量测上加死区（试过横偏 1.2cm 内不修）：指令会在死区边界从 0 突跳到
# 2.6° 转角，叠加低通的相位滞后，车头在 0~2.4° 之间起振。要加就加在
# 输出侧（见 STRAIGHT_W_DEAD）。
STRAIGHT_W_FILTER = 0.35       # 角速度低通系数（20Hz 下 τ≈0.14s）

# ---- 横偏量测的一阶低通（治"蛇形"，2026-11-23 16:50）----
# 用户："无导航的倒车和直行都是一扭一扭、蛇形"。不是控制律发散，是**把
# map 位姿的抖动放大成了舵角摆动**：
#
#   scan_loc 静止时 x 在 -1.00~-1.02 之间跳（±1cm），y 也一样
#   1cm 横偏 -> atan(0.60*0.01/0.12) = 2.86° 转头角
#            -> w = 3.0*0.049 = 0.15 rad/s = 8.6°/s
#
# 输出侧死区 W_DEAD=0.030（≈1.7°/s）拦不住，输出低通只能削幅度、削不掉
# 符号翻转，所以看着就是左右扭。t_wiggle.py（1.5m、1cm 噪声、2.5° 舵角
# 常偏、底盘一阶滞后）：
#
#     噪声  0     -> 角速度换向  3 次
#     噪声  3mm   -> 换向 17 次
#     噪声 10mm   -> 换向 33 次            <- 现场就是这个
#     10mm + 滤波 0.20 -> 换向 14 次
#     10mm + 滤波 0.12 -> 换向  5 次
#     10mm + 滤波 0.08 -> 换向  3 次，峰值 1.14cm（和不滤一样）
#
# ⚠ 别用"降 LAT_K"去治：0.40 时换向 26 次、峰值反涨到 1.59cm。增益低了
# 横偏收不回来，拖着不收敛，噪声照样推着车头摆。LAT_K / YAW_K / W_MAX
# 一律不动，只在量测上加这一道。
#
# 为什么加滤波不牺牲纠偏能力：0.08 的截止约 0.25Hz，而"起步偏 15cm 往线上
# 收"是 0.05Hz 级别的慢变，通得过。实测（y_start=0.15）1.5m 后终点
# 7.52cm、2.0m 后 4.49cm，和无滤波**逐位相同**；被挡掉的只是每帧独立的
# 高频配准抖动。
STRAIGHT_LAT_FILTER = 0.08     # 20Hz 下 τ≈0.62s；设 1.0 = 不滤波（老行为）

# ---- 起步软放 + 舵角上限（治"先大幅度拐角再倒车"的 V 形，2026-11-23 16:46）----
# 用户："两次从 B 倒回 A，车辆都先大幅度拐角，再往后倒车，这种 V 行为很危险。"
#
# 现场（16:45:56 那次）：起步离线 2.2cm、车头偏 0.9°，过程中最大纠偏角 7.2°。
# 看着不起眼，但底盘是把 (v, w) 翻译成**舵角**的（ranger_messenger.cpp）：
#
#     r   = |v| / |w|
#     phi = atan((L/2) / (sqrt(r^2 + (L/2)^2) - T/2))     L=0.494 T=0.364
#     再 ConvertCentralAngleToInner 转一次成可见的内轮角
#
# **同一个 w，v 越小舵角越大。** 代入现场参数：
#
#     v=0.16 w=0.20 -> 中央 20.5° -> 可见内轮 26.4°
#     v=0.03 w=0.10 -> 中央顶满 27.4° -> 可见内轮 40°（收尾爬行时）
#
# t_rev.py 复位现场（离线 2.2cm / 车头偏 0.9° / 1.5m 倒车）：
#
#     现在              起步可见舵角 18.5°（车头偏 -0.9° 时 26.0°），
#                       全程最大 35.0°（都在收尾那 8cm 爬行里）
#     软放 0.40m        起步 6.4°，全程仍 35.5°
#     舵角上限 12°      起步 13.4°，全程 13.4°（爬行不再甩舵）
#     软放 + 舵角 12°   起步 6.4°，全程 11.9°   <- 采用
#
# 两个独立的病，各吃一味药：
#   1. 起步：2.2cm 横偏 -> atan(0.6*0.022/0.12)=6.3° 转头角，clamp 到 6°，
#      车刚松手就要求摆 6°，四轮立刻打到 18~26°。横偏本来就是慢量
#      （1cm 要 10cm 行程才吃得掉），早放开没意义 -> 前 SOFT_DIST 米按行程放开。
#   2. 收尾：爬行 v=0.03 时任何 w 都是大舵角。这里按"允许的最大舵角"反解
#      w 上限，12° 对应 r=1.32m，爬行时 w 只剩 0.023 rad/s（几乎不转），
#      顺带把 r < min_turn_radius(0.4764) 会被底盘判成 SPINNING（原地自转、
#      线速度丢掉）这条路也堵死了。
#
# 代价（t_rev.py 扫描）：软放 0.40m 后 0.5m 短段的终点横偏从 0.03cm 变 0.57cm，
# 1m 以上完全没差别（0.01cm）。舵角上限 12° 不影响任何距离的收敛。
STRAIGHT_SOFT_DIST = 0.40      # 起步前这么多米内横偏修正按行程线性放开，0=关
STRAIGHT_STEER_MAX = math.radians(12.0)   # 直行/倒车允许的最大中央舵角
STRAIGHT_WHEELBASE = 0.494     # ranger mini 3.0（ranger_params.hpp: RangerMiniV2）
STRAIGHT_TRACK = 0.364


def _steer_radius(deg):
    """由中央舵角反解转弯半径（从驱动的 phi 公式反推）。"""
    a = STRAIGHT_WHEELBASE / 2.0
    k = a / math.tan(deg) + STRAIGHT_TRACK / 2.0
    return math.sqrt(max(k * k - a * a, 1e-6))


STRAIGHT_STEER_R = _steer_radius(STRAIGHT_STEER_MAX)   # 12° -> 1.32m

# ---- 直行的反馈源必须是 map，不能是 odom ----
# 颠簸时四轮四转的车轮会瞬间空转，odom 把"轮子转了"记成"车走了/车转了"，
# 而车身其实是被路面顶歪的。控制器拿这个假信号去纠偏，等于追自己的影子：
# 越纠越偏，最后原地打转。
#
# 离线仿真 verify_bumpy.py 跑同样的 2m 直行、同样每 0.4~1m 一次的颠簸：
#     反馈源 odom —— 20/20 次发散，终点横偏 0.66~4.15m，航向累计 1220°
#     反馈源 map  —— 20/20 到位，终点横偏 ≤1.5cm，终点歪头 0.2°
# map 反馈降到 10Hz（scan_loc 实际频率）也还是 20/20、最差 3.0cm；
# 再加 1% 概率的配准跳变（跳 3~10cm）也不散 —— 0.1s 的低通把它吃掉了。
#
# 所以这里直接把 odom 从反馈链路里摘掉。map 万一真的断了就停车，
# 不"降级回 odom"—— 降级回去就是上面那个原地打转。
STRAIGHT_FB_TIMEOUT = 0.6      # map 位姿超过这么久没更新就停车（秒）

# 颠簸本身的瞬时歪头是物理量（路面顶出来的），控制器只能事后拉回。
# 6.9°/s 的角速度上限下，拉回 5° 要约 0.7s，也就是车走 11cm —— 现场看
# 就是"颠了一下，然后自己扳直"。想让扳得更快就调 --w-max，别动增益。

AXIS_ALIGN_TOL = math.radians(0.8)   # 对齐到轴向的容差（起步更直，别斜着出去）
AXIS_ALIGN_MAX = math.radians(12.0)  # 超过这个偏差不自动对齐，报错停
AXIS_ALIGN_W = 0.13                  # 对齐时角速度 rad/s（慢转，不甩）
AXIS_ALIGN_OVER = 5.0                # 转动超出目标这么多度就判失控、立刻停
AXIS_ALIGN_ROUNDS = 2                # 到位后复测，残差还大就再补一轮（最多几轮）
RECT_OFF_TOL = 0.05                  # 目标偏离轴线多远才补一条横移

# ---- 起步回 A ----
# A→B 的 u 只取 B 在轴上的投影，(B-车) 的横向分量是被丢掉的。所以车要是
# 在 A 旁边 20cm 起步，整段就沿一条偏 20cm 的平行线走，到 B 也一样偏 ——
# 现场看就是"一直有固定偏差，怎么纠都纠不回来"。所以起步前先把自己搬回 A。
START_FIX_TOL = 0.04        # 偏差小于 4cm 就不折腾（scan_loc 抖动本身 ~1cm）
START_FIX_MIN_STEP = 0.02   # 小于 2cm 的补偿不动（免得原地蹭）
START_FIX_MAX = 0.50        # 偏差超过这个不自动搬，报错让人确认
START_FIX_TRIES = 2         # 修正轮数（横移 → 直行 → 再量，一般一轮就够）
RETURN_A_MAX = 6.0          # 网页「回 A」按钮允许搬多远（跟单次移动上限一致）

# ---- L1 反应式让障 ----
# 只干一件事：直行被挡 -> 量左右净距 -> 往空的一侧横移一小步 -> 沿原线接着走。
# 它的上限就是它自己的参数：单次 0.35m、一段累计 1.0m、最多 2 次。够绕一个
# 箱子，不够绕"两个左右交错的障碍"，也不做任何预判 —— 需要规划的地方交给
# grid_planner 的栅格 A*。留它在链路里有两个用处：A* 规划失败时的兜底，
# 以及规划好的路上临时多出来的东西（激光看见的、地图上本来没有）。
AVOID_TRIES = 2             # 一段内最多让几次
SIDE_STEP = 0.35            # 单次让开多少 m
SIDE_NEED = 0.90            # 该侧至少要多空才敢让 m
SIDE_BUDGET = 1.00          # 一段内累计让开上限 m
SIDE_MARGIN = 0.45          # 让开时给车身留的余量 m


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_of(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


# ---------------------------------------------------------------- 任务文件
class Mission(object):

    def __init__(self, name):
        self.name = name
        self.path = os.path.join(MISSION_DIR, 'mission_%s.json' % name)
        self.data = {'name': name, 'created': '', 'steps': []}
        self.load()

    def load(self):
        if not os.path.exists(self.path):
            return
        try:
            with open(self.path) as f:
                d = json.load(f)
        except Exception as e:
            print("任务文件解析失败 %s: %s" % (self.path, e))
            return
        if isinstance(d, dict) and 'steps' in d:
            self.data = d

    def save(self):
        if not self.data.get('created'):
            self.data['created'] = time.strftime('%Y-%m-%d %H:%M:%S')
        d = os.path.dirname(self.path)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        tmp = self.path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.data, f, indent=2, ensure_ascii=False)
        # os.replace 在 Linux / Windows 都能覆盖已有文件，os.rename 在
        # Windows 上目标存在会直接报错
        os.replace(tmp, self.path)

    @property
    def steps(self):
        return self.data['steps']

    def append(self, step):
        self.steps.append(step)
        self.save()

    def clear(self):
        self.data['steps'] = []
        self.save()

    def traj_name(self, idx):
        return '%s_s%d' % (self.name, idx + 1)

    def rect_stop(self, s):
        """往返换道段的落点：A 平移一个横移量（C 在轴上的投影）。

        老任务文件里没存 stop 字段，这里按 axis 现算，不写回文件。
        """
        if s.get('stop'):
            return (s['stop'][0], s['stop'][1])
        ax = self.data.get('axis')
        if ax is None:
            return (s['start'][0], s['start'][1])
        r = math.radians(ax['deg'])
        t = s.get('to') or s['end']
        v = (-math.sin(r) * (t[0] - s['start'][0])
             + math.cos(r) * (t[1] - s['start'][1]))
        return (s['start'][0] - math.sin(r) * v,
                s['start'][1] + math.cos(r) * v)

    def last_point(self):
        """上一段跑完之后车停在哪（map 系）。

        导航往返是「去 + 退回来」，停在 start；
        往返换道段停在 A 平移一个横移量的地方（也就是 C）；
        平移 / 横移停在 to。
        这一点如果搞错，下一段的横移量会多算一整段距离。
        """
        for s in reversed(self.steps):
            if s['type'] == 'nav_round':
                return (s['start'][0], s['start'][1])
            if s['type'] == 'rect_round':
                p = self.rect_stop(s)
                return (p[0], p[1])
            if s['type'] in ('shift', 'rect_shift'):
                return (s['to'][0], s['to'][1])
        return None

    def show(self):
        print("任务 %s  (%s)" % (self.name, self.path))
        ax = self.data.get('axis')
        if ax and ax.get('manual'):
            print("  道路轴向 %.2f°（手动输入）" % ax['deg'])
        elif ax:
            print("  道路轴向 %.2f°（参考 (%.2f, %.2f) -> (%.2f, %.2f)）"
                  % (ax['deg'], ax['a'][0], ax['a'][1], ax['b'][0], ax['b'][1]))
        else:
            print("  道路轴向：未定义（正交往返需要先 pick-axis）")
        if not self.steps:
            print("  （空）用 pick-sweep / pick-rect / pick-shift 添加")
            return
        print("  %-4s %-10s %s" % ('#', '类型', '内容'))
        print("  " + "-" * 62)
        for i, s in enumerate(self.steps):
            if s['type'] == 'nav_round':
                a, b = s['start'], s['end']
                print("  %-4d %-10s (%.2f, %.2f) -> (%.2f, %.2f)  %.2fm"
                      % (i + 1, '往返', a[0], a[1], b[0], b[1],
                         math.hypot(b[0] - a[0], b[1] - a[1])))
                tag = ''
                if 'skip_goto' in s:
                    tag = '  就地开录' if s['skip_goto'] else '  先去起点'
                print("       %-10s traj=%s  朝向 %.0f°%s"
                      % ('', s['traj'], math.degrees(b[2]), tag))
            elif s['type'] == 'rect_round':
                a, b = s['start'], s['end']
                t = s.get('to') or b
                tail = ''
                if i > 0 and self.steps[i - 1]['type'] == 'rect_round':
                    ps = self.rect_stop(self.steps[i - 1])
                    if math.hypot(a[0] - ps[0], a[1] - ps[1]) < 0.02:
                        tail = '  （接上一段落点）'
                print("  %-4d %-10s A(%.2f, %.2f) -> B(%.2f, %.2f) -> C(%.2f, %.2f)%s"
                      % (i + 1, '往返换道', a[0], a[1], b[0], b[1], t[0], t[1],
                         tail))
                if ax:
                    r = math.radians(ax['deg'])
                    u = (math.cos(r) * (b[0] - a[0]) + math.sin(r) * (b[1] - a[1]))
                    v = (-math.sin(r) * (t[0] - a[0]) + math.cos(r) * (t[1] - a[1]))
                    # 这里只讲几何形状（直行/后退），讲不了运行时是直行还是导航 ——
                    # 默认闭环直行，加 --nav 才让 ① 走 move_base。
                    w1 = '直行' if u >= 0 else '后退'
                    w2 = '后退' if u >= 0 else '直行'
                    print("       %-10s %s %.2f -> %s %.2f（回 A）-> 横移 %+.2f"
                          % ('', w1, abs(u), w2, abs(u), v))
                    sp = self.rect_stop(s)
                    print("       %-10s 落点 (%.2f, %.2f)"
                          % ('', sp[0], sp[1]))
                    if abs(u) < 0.15 and math.hypot(b[0] - a[0], b[1] - a[1]) > 0.30:
                        print("       %-10s 注意：AB 有 %.2fm，沿轴直行却只有 %.2fm —— "
                              "轴向可能定到 AC 了" % ('', math.hypot(b[0] - a[0], b[1] - a[1]),
                                                    abs(u)))
                else:
                    print("       %-10s 缺轴向，跑不了" % '')
            elif s['type'] == 'shift':
                t = s['to']
                print("  %-4d %-10s 平移到 (%.2f, %.2f)" % (i + 1, '平移', t[0], t[1]))
            elif s['type'] == 'rect_shift':
                t = s['to']
                print("  %-4d %-10s 横移到 (%.2f, %.2f)"
                      % (i + 1, '横移', t[0], t[1]))
            elif s['type'] == 'wait':
                print("  %-4d %-10s %.1f 秒" % (i + 1, '等待', s.get('sec', 1.0)))
            else:
                print("  %-4d %-10s %s" % (i + 1, s['type'], s))


# ---------------------------------------------------------------- 位姿
class PoseSource(object):

    def __init__(self, frame):
        self.frame = frame
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf)

    def get(self, timeout=0.5, quiet=False):
        p = self.get_stamped(timeout, quiet)
        return None if p is None else p[:3]

    def get_stamped(self, timeout=0.5, quiet=False):
        """多返回一个时间戳，用来判断这帧是不是"活着"的。

        tf2 的 Time(0) 拿到的是缓冲区里最新那帧，scan_loc 一挂，位姿就冻结成
        常数，lookup 照样成功 —— 光看有没有值判断不出死活，必须看戳。
        """
        try:
            t = self.buf.lookup_transform(self.frame, 'base_link',
                                          rospy.Time(0), rospy.Duration(timeout))
        except Exception as e:
            # 以前这里静默 return None，出问题只剩一句「拿不到 map 位姿」，
            # 看不出是缺 map->odom、还是 base_link 根本没发布。
            if not quiet:
                rospy.logwarn_throttle(3.0, "tf %s -> base_link 取不到: %s",
                                       self.frame, e)
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, yaw_of(t.transform.rotation), t.header.stamp.to_sec())

    def wait(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            p = self.get(0.5, quiet=True)
            if p is not None:
                return p
            rospy.sleep(0.1)
        return None


# ---------------------------------------------------------------- 运动基座
class BaseMover(object):
    """直行 / 横移 / 原地微调共用的底座：/cmd_vel、odom 位姿、激光净距。

    scan 按优先级同时订几个：/scan_filtered（导航用的）、/scan_full、
    /scan，谁先到用谁。只订 /scan_full 是踩过的坑 —— robot_up.sh 起的
    系统里根本没有这个话题，安全框等于不存在。
    """

    SCAN_TOPICS = ('/scan_filtered', '/scan_full', '/scan')

    def __init__(self):
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.pose = PoseSource('odom')
        self.scan = None
        self.scan_src = None
        # 调用方注入的 Rotator（Runner.setup / static_nav.setup 往里塞）。
        # 直行起步发现车头歪得超过纠偏能力时，先用它摆正，而不是直接放弃 ——
        # 用户看到的表现就是"点了直行，什么也没动，报个失败"。
        self.rot = None
        for t in self.SCAN_TOPICS:
            rospy.Subscriber(t, LaserScan, self._scan_cb, queue_size=2,
                             callback_args=t)

    def _scan_cb(self, msg, topic=None):
        self.scan = msg
        self.scan_src = topic

    def _clear_ahead(self, theta_world, half_window=6, max_r=3.0):
        """量运动方向上的净距（中位数，抗单点噪声）。

        theta_world 是**车身系**角度，正前 0、正后 ±pi。
        scan 的 frame 现在是 base_link（point_to_scan.launch 里设了
        target_frame=base_link），所以这里不用再补雷达那 0.3m 的偏移。
        设成 livox_frame 的话，0° 指的是"雷达正前"而不是"车头正前"。

        返回值**不小于 SCAN_BLIND（0.6m）**：比这更近的地方雷达就是瞎的，
        不是"没有障碍"，是"看不到"。判断距离的阈值必须大于它。
        """
        if self.scan is None:
            return None
        m = self.scan
        i = int(round((theta_world - m.angle_min) / m.angle_increment))
        vals = []
        for k in range(-half_window, half_window + 1):
            j = i + k
            if 0 <= j < len(m.ranges):
                r = m.ranges[j]
                if r == r and r < max_r:
                    vals.append(r)
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def _stop(self):
        self.pub.publish(Twist())


# ---------------------------------------------------------------- 平移
class Shifter(BaseMover):
    """按车体系 (dx, dy) 做 PARALLEL 平移。

    反馈用 map（scan_loc 的激光配准）：侧移时底盘 odom 的 yaw 会崩（1 秒
    掉 36°），拿它闭环必然时好时坏，详见 run() 里那段注释。

    长距离横移会分段（SHIFT_SEG）：侧移走远了车头会慢慢歪，每段之间停一下
    摆正车头、前后挪一小步把 y 拉回线上。给了 straight / rot 才做这一步，
    没给就退化成"只报告不修正"（static_nav、离线脚本是这样用的）。
    """

    def __init__(self, map_src=None, straight=None, rot=None):
        BaseMover.__init__(self)
        # 仅用于"停稳后量残差"。横移过程中绝不拿它闭环：移动中 scan_loc
        # 每帧都在跳，拿它做反馈等于自己给自己加噪声。
        self.map_src = map_src
        # 中途修正用的两个 mover（共用同一个 /cmd_vel）。None = 不做修正。
        self.straight = straight
        self.rot = rot

    def _can_mid(self):
        return self.map_src is not None and (self.rot is not None
                                            or self.straight is not None)

    def run(self, dx, dy, target_xy=None, segments=True):
        d = math.hypot(dx, dy)
        if d < SHIFT_TOL:
            rospy.loginfo("平移量 %.3fm 小于容差，跳过", d)
            return True

        theta = math.atan2(dy, dx)
        deg = math.degrees(theta)

        # ---- 正侧移主动斜走（见文件头 SHIFT_SKEW）----
        # theta_go 是**实际要发的方向**（起始车头系），theta 仍是目标方向。
        # progress / perp 全部投到 theta 上，所以 remain 判据和落点语义不变；
        # 区别只是车沿 theta_go 走，每米带出 tan(SKEW) 的纵向分量，由段末
        # _mid_fix 按几何精确补掉。
        skew = 0.0
        if SHIFT_SKEW > 0.1 and abs(math.cos(theta)) < SHIFT_SKEW_TRIG:
            # 偏到车头前方那一侧（vx > 0）。不能往 90.x° 偏：vx 变负时驱动
            # 按 sign(vx)*hypot 反号、舵角再加 180°，车会朝反方向横移。
            skew = math.radians(SHIFT_SKEW) * (1.0 if math.sin(theta) >= 0
                                               else -1.0)
        theta_go = theta - skew

        warn = ''
        if skew:
            warn = '（斜走 %.1f°，每米带 %.1fcm 纵向，段末补）' % (
                math.degrees(abs(theta_go)),
                math.tan(abs(skew)) * 100)
        elif abs(math.cos(theta)) < 1e-3:
            real = math.degrees(math.atan2(abs(math.sin(theta)), SHIFT_VX_MIN))
            warn = '（正侧移，实际按 %.2f° 走，纵向多 %.0fcm）' % (
                real, d * math.cos(math.radians(real)) * 100)

        # 先停稳再取起点：上一段刚松手时车还在滑，此时取的 p0 会是一个
        # 还在动的位姿，后面所有 progress 都从这儿起算，起点本身就偏了。
        self._stop()
        rospy.sleep(0.35)

        # ---- 反馈源：map 优先 ----
        # 2026-11-23 实测（webui.log 14:54 / odom_fusion.log）：
        # PARALLEL 侧移时底盘 odom 的 yaw 会崩 —— 1 秒内从 179° 掉到 143°，
        # 位置也跟着失真；同一时刻 scan_loc 一直报 -144.0°，车头一动没动。
        # 四轮横滚时差速模型算不出 yaw，这是底盘原理问题，不是标定问题。
        # 拿这种 odom 闭环，两种失败都实际发生过：
        #   · 误判车头歪 8° → 刚起步 1 秒就中止（车实际没转）
        #   · progress 被方向误差吃掉 → 走 0.56m 才认为走了 0.26m → 冲过头
        # map 位姿（scan_loc）是激光配准的真值，侧移全程分数 0.99，
        # map->odom 由 tf 以 30Hz 插值发布，够 20Hz 控制环用。
        # 拿不到 map 才退回 odom（并明确警告）。
        fb = self.pose
        p0 = None
        if self.map_src is not None:
            p0 = self.map_src.get(1.0)
            if p0 is not None:
                fb = self.map_src
        if p0 is None:
            p0 = self.pose.wait(5.0)
            fb = self.pose
            if p0 is not None:
                rospy.logwarn("拿不到 map 位姿，平移退回 odom 反馈 —— "
                              "侧移时 odom 的 yaw 不可信，横移可能歪")
        if p0 is None:
            rospy.logerr("拿不到位姿，平移中止")
            return False
        yaw0 = p0[2]
        # 记一份 odom 的起始 yaw，只用于收尾时对比"odom 说转了多少 /
        # map 说转了多少" —— 侧移时两者差得越大，越说明 odom 不可信。
        p0_odom = self.pose.get(0.5) if fb is self.map_src else None
        # 目标方向换算到反馈源的世界系（map 或 odom 系）
        th_w = wrap_pi(yaw0 + theta)
        cw, sw = math.cos(th_w), math.sin(th_w)

        rospy.loginfo("平移 %.3fm，方向 %.1f°（反馈 %s）%s",
                      d, deg, fb.frame, warn)

        # 分段：一级分段走到 SHIFT_SEG 就停一次做修正。短横移（<SHIFT_SEG）
        # 只有一段，等于不分段，行为和老版本一致。
        seg = min(SHIFT_SEG, d) if segments else d
        # 斜走的沿轴预算随距离线性长（tan3° = 5.2cm/m）。分段时每段末补掉，
        # 所以只剩最后不到一段；不分段时全压在 _shift_fix 上，而它两轮上限
        # 24cm —— 3m 以上就补不完，落点会带着十几厘米的纵向残差。
        if skew and not segments and d > SHIFT_SEG + 0.2:
            rospy.logwarn("斜走 %.0f° 却不分段：%.2fm 会累积 %.0fcm 沿轴预算，"
                          "收尾补位（两轮 24cm）可能吃不下，建议开分段",
                          math.degrees(abs(skew)), d,
                          d * math.tan(abs(skew)) * 100)
        mid_n = 0
        mid_cap = int(d / SHIFT_SEG) + 3      # 防止修正失败时反复停
        last_fix = -1.0

        rate = rospy.Rate(20)
        t0 = time.time()
        timeout = d / max(SHIFT_SPEED, 0.05) * 5.0 + 15.0
        ok = False
        yaw_warned = False
        last_p = None
        last_stamp = None
        stale_n = 0
        while (not rospy.is_shutdown() and not STOP.is_set()
               and time.time() - t0 < timeout):
            ps = fb.get_stamped(0.05)
            if ps is None:
                rate.sleep()
                continue
            p = ps[:3]

            # 配准跳变保护：0.16m/s、30Hz 时每帧才 5mm，单帧跳 15cm 以上
            # 一定是匹配跳了。丢这一帧，别让它把 progress 一把带飞。
            if last_p is not None:
                jump = math.hypot(p[0] - last_p[0], p[1] - last_p[1])
                if jump > 0.15:
                    rospy.logwarn_throttle(1.5, "位姿单帧跳 %.2fm，本帧丢弃",
                                           jump)
                    rate.sleep()
                    continue
            last_p = p

            # map 位姿冻结检测：scan_loc 挂了会一直回同一个 stamp，
            # 位姿冻成常数，闭环会拿假数据一路纠下去。
            if fb is self.map_src:
                if ps[3] == last_stamp:
                    stale_n += 1
                    if stale_n > 90:        # 30Hz 下约 3 秒
                        rospy.logerr("map 位姿 3 秒没更新（scan_loc 挂了？），"
                                     "平移中止")
                        break
                else:
                    stale_n = 0
                    last_stamp = ps[3]

            dwx, dwy = p[0] - p0[0], p[1] - p0[1]
            progress = cw * dwx + sw * dwy
            perp = -sw * dwx + cw * dwy
            remain = d - progress

            dyaw = wrap_pi(p[2] - yaw0)
            dyaw_deg = math.degrees(dyaw)

            # ---- 中途修正：分段走 + 摆正车头 + 前后挪补 y ----
            # 触发条件（三选一）：
            #   · 走到本段终点（分段）
            #   · 车头歪超过 SHIFT_MID_YAW（1.5°，再走下去就是歪着平移）
            #   · y 偏超过 SHIFT_MID_PERP（3cm，且距上次修正已走了 8cm，
            #     否则刚修完没效果会原地反复停）
            # 修完 continue 重算投影，进度仍按起始点 p0 算，不受影响。
            if (segments and self._can_mid() and mid_n < mid_cap
                    and remain > SHIFT_SEG_MIN and progress > 0.12):
                # 斜走时 perp 有一份是**几何预算内的**（本段距离 x tan(skew)），
                # 不是漂移。把它从触发阈值里扣掉，否则 5° 斜走每 0.35m 就会
                # 因为"y 偏 3cm"停一次，白白多停一倍次数。
                perp_free = abs((progress - max(0.0, last_fix))
                                * math.tan(skew))
                why = ''
                if progress >= seg - 0.02:
                    why = '分段'
                elif abs(dyaw_deg) > SHIFT_MID_YAW:
                    why = '车头歪'
                elif (abs(perp) > SHIFT_MID_PERP + perp_free
                      and progress - last_fix > 0.08):
                    why = 'y 偏'
                if why:
                    self._stop()
                    got = self._mid_fix(yaw0, th_w, p0, why)
                    mid_n += 1
                    last_fix = progress
                    if got is not None:
                        progress, perp = got
                        seg = progress + SHIFT_SEG
                    else:
                        # 拿不到位姿 / 修不了：别再停了，剩下的交给收尾补位
                        segments = False
                    rospy.sleep(0.15)
                    continue

            if abs(dyaw_deg) > SHIFT_YAW_MAX:
                rospy.logwarn("朝向偏了 %.1f°，平移中止（先摆正再横移）",
                              dyaw_deg)
                break
            if (abs(math.degrees(dyaw)) > SHIFT_YAW_WARN
                    and not yaw_warned):
                # 位置还是准的（下面把 dyaw 从指令方向里减掉了），只是车头
                # 歪着走，收尾要摆正。提示一次，不刷屏。
                rospy.logwarn("横移中车头歪了 %.1f°（位置仍按起始车头系走，"
                              "结束时摆正）", math.degrees(dyaw))
                yaw_warned = True

            # 到位判据只认"沿目标方向走够"，不再和 perp 一起用 AND。
            #
            # 老写法是 `remain <= TOL and abs(perp) <= PERP_TOL`，看着更严谨，
            # 实际是个死锁：正侧移 theta = ±90°，想修 perp 就得往 90.x° 拐，
            # 而驱动 max_steer_angle_parallel 卡在 89.95°，那一侧根本没有
            # 自由度（下面 theta_cmd 的 clamp 也是同一个原因）。于是 perp 只能
            # 单调长到 2~3cm 就卡住，"垂直压在线上"这个条件永远不满足，
            # remain 早就到 0 了循环还在跑，以 CREEP 0.04m/s 一点一点蹭，
            # 一直蹭到撞上 `progress > d + 0.30` 的保护线才停。
            #
            # 2026-11-23 实车日志（A->C 横移）就是这条路径：
            #   14:36:42 开始，指令 1.198m / 0.16m/s，本该 7.5s
            #   14:36:56 左右 odom 已到 1.168m（remain <= TOL），不停
            #   之后 6.0s 一直按 CREEP 蹭，14:37:02 才退出，odom 1.421m
            #   map（scan_loc）实测 1.509m —— 多走 31cm，落点偏差 0.32m
            # perp 最后报 +0.015（刚巧压线）纯属运气，不是闭环修出来的。
            #
            # 现在：走够就停，perp 只当诊断量打日志，残差交给调用方用 map
            # 复测后补一次（那边有轴向和目标点，能拆成沿轴/侧向）。
            if remain <= SHIFT_TOL:
                ok = True
                break

            # 保护线从 0.30 收到 0.08：以前 0.30 是"反正到不了位就让它多走点"
            # 的兜底，结果它就是那 30cm 偏差的来源。真正到位判据修好后，
            # 这条只用来兜 odom 单帧跳变，8cm 足够。
            if progress > d + 0.08:
                rospy.logwarn("冲过头（%.2fm > %.2fm），中止", progress, d)
                break

            # scan 的 frame 就是车身系，theta 直接可用，不要再加 yaw0
            # 斜走时实际方向是 theta_go，比目标方向更靠车头，两边都查一次取
            # 小的：theta 管"横过去会不会蹭墙"，theta_go 管"车头前留没留够
            # 那 3cm 纵向余量"。
            clr = self._clear_ahead(theta)
            if skew:
                c2 = self._clear_ahead(theta_go)
                if c2 is not None:
                    clr = c2 if clr is None else min(clr, c2)
            if clr is not None and clr < SHIFT_CLR_MIN:
                rospy.logwarn("运动方向只剩 %.2fm，平移中止", clr)
                break

            if remain > 0.25:
                v = SHIFT_SPEED
            elif remain > 0.10:
                v = SHIFT_SLOW
            else:
                v = SHIFT_CREEP

            # ---- 指令方向（当前车体系）----
            # theta_go 是在**起始车头系**里算出来的，而 /cmd_vel 是当前车体系
            # 的。车头已经歪了 dyaw 的话，指令必须把这个偏差减掉，车在世界系
            # 里才仍然沿 yaw0+theta_go 走。以前直接发 theta，等于"车头歪多少、
            # 轨迹就斜多少"：正侧移歪 3° 走 1.8m 就带出 9cm 纵向位移。
            theta_cmd = theta_go - dyaw
            corr = 0.0
            # 斜走时不修实时 perp。想减小 perp 只能把角度往 90° 推，而 90°
            # 是奇异点（推到那儿就被裁 89.95°），净效果是抵消掉斜走、退回老
            # 问题；而且斜走本身的 perp 是预算内的几何量，不是要纠的误差。
            # 真正的收口在段末 _mid_fix：车停下、用 map 量准、解 2x2 一次补到
            # 零，比在路上顶着限幅瞎拐准得多。
            if (not skew and remain > 0.15 and abs(perp) > SHIFT_PERP_TOL
                    and abs(math.cos(theta)) > 0.08):
                corr = math.atan2(SHIFT_PERP_K * perp,
                                  max(remain, SHIFT_PERP_MIN_REM))
                corr = max(-SHIFT_PERP_MAX, min(SHIFT_PERP_MAX, corr))
                theta_cmd -= corr
            # PARALLEL 模式下 vel 的符号由 linear.x 决定（ranger_messenger.cpp
            # 里 vel = sign(vx)*hypot），vx 一旦变负整车就反着走，所以方向
            # 必须卡在驱动上限 max_steer_angle_parallel = 1.570rad
            # (89.9544°) 以内。
            # 取 89.90 而不是早先的 89.5：89.5° 时 vx = 0.16*cos(89.5°)
            # = 1.4mm/s，方向恒定，十几秒累积 2~3cm 纵向漂移 —— 正是把 perp
            # 单向推着长、让老 AND 判据永远不满足的那股力。89.90° 只剩
            # 0.28mm/s（20 秒 5.6mm），留 0.05° 余量。
            # 纯侧移时"往远离车头那一侧"的修正没有自由度（90° 是奇异点），
            # 那侧残差交给 _shift_fix 用 map 复测补。
            lim = math.radians(89.90)
            if theta_cmd > lim:
                theta_cmd = lim
            elif theta_cmd < -lim:
                theta_cmd = -lim

            vx = v * math.cos(theta_cmd)
            vy = v * math.sin(theta_cmd)
            # 驱动只看 linear.y != 0 进 PARALLEL；vx 只用来算舵角
            # atan(vy/vx)，所以给一个极小非零值就够了 —— 给大了会把
            # 90° 的侧移掰成 85°。这里用 max 而不是 copysign：必须保证
            # vx 恒为正，否则 vel 反号。
            vx = max(vx, SHIFT_VX_MIN)
            cmd = Twist()
            cmd.linear.x = vx
            cmd.linear.y = vy
            cmd.angular.z = 0.0     # PARALLEL 分支根本不读它，见文件头
            self.pub.publish(cmd)
            rate.sleep()

        self._stop()
        end = fb.get(0.05) or p0
        dwx, dwy = end[0] - p0[0], end[1] - p0[1]
        # 必须投到目标方向 th_w 上。投到车头方向的话，90° 侧移只能得到
        # d*cos90 ≈ 0，日志会误报"走了 0.002/1.83m"，看起来像完全没动。
        done = cw * dwx + sw * dwy
        perp = -sw * dwx + cw * dwy
        rospy.loginfo("平移%s：沿目标方向 %.3f/%.3fm，横向偏差 %+.3fm，朝向偏 %+.1f°",
                      '完成' if ok else '未到位', done, d, perp,
                      math.degrees(wrap_pi(end[2] - yaw0)))
        if skew:
            rospy.loginfo("    斜走 %.1f°：纵向预算 %+.1fcm（段末已补的就不再算在此）",
                          math.degrees(abs(theta_go)),
                          done * math.tan(abs(skew)) * 100)

        # 诊断：同样的时间窗里 odom 认为车头转了多少。上一轮失败就是被
        # odom 的假 yaw 触发"歪 8° 中止"，而车根本没转 —— 这条日志以后
        # 一眼就能分辨"车真歪"还是"odom 崩了"。
        if p0_odom is not None:
            eo = self.pose.get(0.05)
            if eo is not None:
                dy_map = math.degrees(wrap_pi(end[2] - yaw0))
                dy_odom = math.degrees(wrap_pi(eo[2] - p0_odom[2]))
                msg = ("yaw 对照：map %+.1f° / odom %+.1f°"
                       % (dy_map, dy_odom))
                if abs(dy_odom - dy_map) > 3.0:
                    rospy.logwarn(msg + "  ← odom 在侧移时崩了，已按 map 走")
                else:
                    rospy.loginfo(msg)

        # 停稳后拿 map 复核一次。odom 侧移方向有 5~6% 的比例误差，只靠它
        # 判到位，落点必然差几厘米（2026-11-23：odom 1.421 / map 1.509）。
        # 这里只报告，不自己再动 —— 残差得按轴向拆成沿轴/侧向，那是调用方
        # （do_rect_round，手里有 ax 和目标点）的事。
        if target_xy is not None and self.map_src is not None:
            rospy.sleep(0.5)
            pm = self.map_src.get(1.0)
            if pm is not None:
                ex, ey = pm[0] - target_xy[0], pm[1] - target_xy[1]
                gap = math.hypot(ex, ey)
                rospy.loginfo("平移后 map 实测：离目标 (%+.3f, %+.3f)，共 %.3fm%s",
                              ex, ey, gap,
                              '' if gap <= 0.025 else '  ← 需要复测补位')
        return ok

    # ------------------------------------------------------------ 中途修正
    def _mid_fix(self, yaw_ref, th_w, p0, why=''):
        """横移中途停一下：摆正车头 + 前后挪一点把 y 拉回线上。

        返回修正后的 (progress, perp)，拿不到 map 位姿返回 None。

        为什么必须停车做：PARALLEL 模式下底盘只认 linear.y，angular.z 被
        完全忽略（ranger_messenger.cpp 的 TwistCmdCallback），**不能边移边
        转**。所以只能停 → 转 → 挪 → 接着移，和现场手动操作一模一样。

        y 偏的修正方向不是"往车头正前方"就够的：目标方向是 th_w，要让车沿
        它的法向挪 -perp。车体只有两个自由度（车头前后、车体左右），把需要
        的位移向量按这两个方向分解、各走一步，就能一次到位（见 _mid_perp）。
        """
        q = self.map_src.get(1.0)
        if q is None:
            rospy.logwarn("    中途修正：拿不到 map 位姿，跳过")
            return None
        # 刚松手车还在滑，等它停稳再量（不然量到的是滑行中的位姿）
        rospy.sleep(0.25)
        q = self.map_src.get(1.0) or q

        cw, sw = math.cos(th_w), math.sin(th_w)

        def measure(p):
            dx, dy = p[0] - p0[0], p[1] - p0[1]
            return cw * dx + sw * dy, -sw * dx + cw * dy

        prog, perp = measure(q)
        dyaw = math.degrees(wrap_pi(q[2] - yaw_ref))
        rospy.loginfo("    ↻ 中途修正（%s，已走 %.2fm）：车头 %+.1f°，"
                      "y 偏 %+.0fcm", why, prog, dyaw, perp * 100)

        # 1) 摆正车头。Rotator 用 odom 的**相对**角度闭环，转 1~8° 这段
        #    odom 是准的（崩的是侧移时的 yaw，不是原地转）。转完用 map 再量
        #    一次 —— 万一 odom 那一秒正好跳了，还有第二次机会。
        for _ in range(2):
            if self.rot is None:
                break
            dyaw = math.degrees(wrap_pi(q[2] - yaw_ref))
            if abs(dyaw) <= 1.0:
                break
            if not self.rot.to(yaw_ref, map_src=self.map_src):
                rospy.logwarn("      摆正没成（偏差 %.1f° 超上限？），"
                              "按当前车头继续", dyaw)
                break
            rospy.sleep(0.25)
            q = self.map_src.get(1.0) or q
        rospy.loginfo("      车头 %+.1f°",
                      math.degrees(wrap_pi(q[2] - yaw_ref)))
        _, perp = measure(q)

        # 2) 把 y 挪回线上。一次最多修 SHIFT_MID_STEP，分两轮收。
        for _ in range(SHIFT_MID_TRIES):
            if abs(perp) <= 0.015:
                break
            if not self._mid_perp(perp, q, yaw_ref, th_w):
                break
            q = self.map_src.get(0.6)
            if q is None:
                break
            _, perp = measure(q)

        q = self.map_src.get(0.6) or q
        prog, perp = measure(q)
        rospy.loginfo("    ↻ 修正完毕：已走 %.2fm，y 偏 %+.1fcm，车头 %+.1f°",
                      prog, perp * 100, math.degrees(wrap_pi(q[2] - yaw_ref)))
        return prog, perp

    def _mid_perp(self, perp, q, yaw_ref, th_w):
        """把 y 方向残差 perp 拆成"车头前后 S + 车体左右 L"两步走掉。

        需要的位移向量是 -perp * n（n = 目标方向的左法向）。车体给我们的
        两个方向是 (cos yaw_ref, sin yaw_ref) 和它的左法向，解个 2x2 就有
        L、S（det 恒为 -1，永远可解）。纯 90° 侧移时 L 会解到 ≈0，退化成
        "只前后挪"；斜着横移时两个都用得上。
        """
        fx, fy = math.cos(yaw_ref), math.sin(yaw_ref)      # 车头
        lx, ly = -math.sin(yaw_ref), math.cos(yaw_ref)     # 车体左
        nx, ny = -math.sin(th_w), math.cos(th_w)           # 目标方向左法向
        dx, dy = -perp * nx, -perp * ny
        det = lx * fy - ly * fx                            # = -1
        L = (dx * fy - dy * fx) / det
        S = (lx * dy - ly * dx) / det
        lim = SHIFT_MID_STEP
        L = max(-lim, min(lim, L))
        S = max(-lim, min(lim, S))
        rospy.loginfo("      微调：前后 %+.0fcm / 侧向 %+.0fcm",
                      S * 100, L * 100)

        ok = False
        if abs(S) > 0.02 and self.straight is not None:
            # line=q[:2]：横偏就按当前位置量，等于"只走直线、别自己拐着修"，
            # y 的残差已经由这一步的几何量算好，不需要 Stanley 再插一手。
            if self.straight.along(S, yaw_ref, map_src=self.map_src,
                                   line=q[:2]):
                ok = True
            else:
                rospy.logwarn("      前后微调没走成（前方有障碍？）")
        if abs(L) > 0.02:
            # segments=False：微调自己不再分段，否则会递归套娃
            if self.run(0.0, L, segments=False):
                ok = True
            else:
                rospy.logwarn("      侧向微调没走成")
        return ok


# ---------------------------------------------------------------- 直行 / 后退
class Straight(BaseMover):
    """朝向锁死的直线运动，正值前进、负值后退。

    参考方向 yaw_ref（map 系）由调用方给定，一般是道路轴向。车头全程
    保持 yaw_ref 不动，只在跑偏时给一点 angular.z 修正：

        yaw_des = yaw_ref - sgn * atan2(K * lat, v)      (Stanley 形式)
        w       = clamp(K_YAW * (yaw_des - yaw), ±W_MAX)

    sgn = +1 前进 / -1 后退。后退时横向修正的符号要翻，否则会越修越偏。
    W_MAX 只有 0.12 rad/s，所以看起来永远是"微微修正"，不会出现甩头。

    反馈一律取 map 系（scan_loc 的配准结果），不取 odom：颠簸和打滑会让
    odom 说谎，详见文件头 STRAIGHT_FB_TIMEOUT 那段的仿真数据。
    """

    def along(self, dist, yaw_ref, map_src=None, line=None):
        """沿 yaw_ref 走 dist（带符号）。

        line=(x, y) 可选：横向偏差按**这条固定线**量，而不是按"进入时的位置"量。
        不给 line 时，起步哪怕偏 15cm，也会沿一条偏 15cm 的平行线走完全程 ——
        车子自己能"感觉正"，但相对原本的 A→B 那条线一直是偏的。给了 line
        （A 点），横偏就是到 AB 的真实距离，车会一路往线上收。
        沿轴进度仍然从进入位置起算，行为不变。
        """
        if abs(dist) < STRAIGHT_TOL:
            rospy.loginfo("直行量 %.3fm 小于容差，跳过", abs(dist))
            return True

        d = abs(dist)
        sgn = 1.0 if dist > 0 else -1.0
        word = '直行' if sgn > 0 else '后退'

        # ---- 选反馈源 ----
        fb = map_src
        ax = yaw_ref
        if fb is None:
            # 老调用点没传 map_src。这里退回 odom，但要换算轴向，
            # 并明确警告：颠簸工况下 odom 反馈会发散。
            rospy.logwarn("%s没给 map 位姿源，退回 odom 反馈 —— "
                          "颠簸/打滑时可能越纠越偏", word)
            fb = self.pose
            pm = PoseSource('map').get(1.0)
            pn = self.pose.wait(2.0)
            if pm is not None and pn is not None:
                ax = wrap_pi(yaw_ref - wrap_pi(pm[2] - pn[2]))

        p0 = fb.wait(3.0)
        if p0 is None:
            rospy.logerr("拿不到 %s 位姿，%s中止", fb.frame, word)
            return False

        # 起步前先看车头到底正不正。偏超过 6°（纠偏上限）就别硬走 —— 靠
        # 6° 的能力硬拉，车会斜着蹭一路，看着就像"航向没纠正就开跑"。
        #
        # 但"偏了"不等于"放弃"。以前这里直接 return False，配合 Rotator 用
        # odom 闭环的毛病（转 0.9° 实际转 15°），现场表现就是"点直行，车不
        # 动，报个失败"，而且时好时坏。现在先让 Rotator 摆一次（它自己有
        # map 闭环 + 超转保护），摆完重新取位姿再判。
        dev = wrap_pi(p0[2] - ax)
        if abs(dev) > STRAIGHT_HEAD_MAX:
            if abs(dev) <= AXIS_ALIGN_MAX and self.rot is not None:
                rospy.logwarn("%s前车头偏 %.1f°（纠偏能力 %.0f°），先摆正再走",
                              word, math.degrees(dev),
                              math.degrees(STRAIGHT_HEAD_MAX))
                # 一定要给 map 源：fb 有可能是 odom（降级路径），拿 odom 闭环
                # 摆正就是刚才那个"转 0.9° 实际 15°"的老 bug。
                if not self.rot.to(ax, map_src=map_src):
                    rospy.logerr("%s起步前摆正没成功，放弃本段", word)
                    return False
                p0 = fb.wait(3.0)
                if p0 is None:
                    rospy.logerr("摆正后拿不到 %s 位姿，%s中止", fb.frame, word)
                    return False
                dev = wrap_pi(p0[2] - ax)
            if abs(dev) > STRAIGHT_HEAD_MAX:
                rospy.logerr("%s前车头仍偏 %.1f°（上限 %.0f°），需要人工摆车",
                             word, math.degrees(dev),
                             math.degrees(STRAIGHT_HEAD_MAX))
                return False

        rospy.loginfo("%s %.3fm（轴向 %.0f°，反馈 %s）", word, d,
                      math.degrees(yaw_ref), fb.frame)
        self._stop()
        rospy.sleep(0.2)

        c, s = math.cos(ax), math.sin(ax)

        # 横偏的参考线。默认（line=None）就是"进入时那条平行线"，此时起步
        # 偏多少、全程就偏多少；给了 line 就按这条固定线量，真能收回原路径。
        if line is None:
            lx, ly = p0[0], p0[1]
        else:
            lx, ly = line[0], line[1]
        lat0 = -s * (p0[0] - lx) + c * (p0[1] - ly)
        if line is not None and abs(lat0) > 0.02:
            # 6° 的纠偏能力，1cm 横偏大约要 10cm 行程才能吃掉：15cm 就得好几米。
            # 所以真偏得多，靠"沿路收"是不现实的，得在起步前先挪回去
            # （do_rect_round 的 _return_to 干这个）。
            rospy.loginfo("%s 起步离线 %.1fcm，本段会往线上收", word,
                          abs(lat0) * 100)

        rate = rospy.Rate(20)
        t0 = time.time()
        timeout = d / max(STRAIGHT_SPEED, 0.05) * 6.0 + 15.0
        ok = False
        blocked = 0
        w_f = 0.0
        lat_f = None        # 横偏量测低通的状态（见 STRAIGHT_LAT_FILTER）
        self.last_lat = 0.0
        self.last_head = 0.0
        # 新鲜度追踪：map 位姿的 stamp 一直不变 = scan_loc 停了，
        # 此时位姿冻结，闭环会拿一个假常数一路纠下去。
        last_stamp = None
        last_fresh = time.time()
        max_lat = 0.0
        max_dev = 0.0

        while (not rospy.is_shutdown() and not STOP.is_set()
               and time.time() - t0 < timeout):
            ps = fb.get_stamped(0.05)
            if ps is None:
                rate.sleep()
                continue
            p = ps[:3]

            if fb.frame == 'map':
                if last_stamp is None or ps[3] > last_stamp:
                    last_stamp = ps[3]
                    last_fresh = time.time()
                elif time.time() - last_fresh > STRAIGHT_FB_TIMEOUT:
                    self._stop()
                    rospy.logerr("map 位姿 %.1fs 没更新（scan_loc 挂了？），"
                                 "盲走会跑偏，%s中止",
                                 time.time() - last_fresh, word)
                    return False

            # 位移投到轴向 / 横向
            wx, wy = p[0] - p0[0], p[1] - p0[1]
            along = c * wx + s * wy
            progress = sgn * along
            # 横偏一律相对参考线（lx, ly）量：line=None 时它就等于 p0，
            # 退化成原来的"相对进入点"，老调用点行为不变。
            lat = -s * (p[0] - lx) + c * (p[1] - ly)
            # 控制用滤过的横偏，日志/收尾判据用原始值。
            # map 位姿 ±1cm 的配准抖动乘 LAT_K/V_REF 就是 2.9° 转头角，
            # 不滤的话车头会跟着抖 —— 见 STRAIGHT_LAT_FILTER 那段。
            if lat_f is None or STRAIGHT_LAT_FILTER >= 0.999:
                lat_f = lat
            else:
                lat_f += STRAIGHT_LAT_FILTER * (lat - lat_f)
            lat_ctrl = lat_f
            # 起步软放：前 SOFT_DIST 米内按行程比例放开横偏修正。
            # 为什么：2cm 横偏就会要求 6° 转头角（见 STRAIGHT_SOFT_DIST 注释），
            # 车刚松手就摆 6°，四轮直接打到 20° 上下 —— 现场就是"先大幅度
            # 拐角，再往后倒"的 V 形。横偏是慢量，早放开只会拼命打舵。
            if STRAIGHT_SOFT_DIST > 0:
                lat_ctrl = lat_f * max(0.0, min(1.0,
                                                progress / STRAIGHT_SOFT_DIST))
            remain = d - progress

            if remain <= STRAIGHT_TOL:
                ok = True
                break
            if progress > d + 0.35:
                rospy.logwarn("冲过头（%.3fm > %.3fm），中止", progress, d)
                break

            # 行进方向的激光保险
            clr = self._clear_ahead(0.0 if sgn > 0 else math.pi)
            if clr is not None and clr < STRAIGHT_SAFE:
                self._stop()
                rospy.logwarn("%s方向只剩 %.2fm，停车", '车头' if sgn > 0 else '车尾', clr)
                blocked += 1
                if blocked > 20:          # 持续 1 秒
                    rospy.logerr("障碍持续，%s中止", word)
                    break
                rate.sleep()
                continue
            blocked = 0

            if remain > 0.25:
                v = STRAIGHT_SPEED
            elif remain > 0.08:
                v = STRAIGHT_SLOW
            else:
                v = STRAIGHT_CREEP

            # 收尾系数：0.30m 处 1，到点 0。修正角上限和角速度上限共用。
            tail_k = 1.0
            if remain < STRAIGHT_HEAD_TAPER:
                tail_k = max(0.0, remain) / STRAIGHT_HEAD_TAPER

            # Stanley：横偏 -> 期望转头角。
            # 分母用参考速度，不是当前速度 —— 否则减速会把纠偏角放大，
            # 越靠近终点摆得越凶（详见 STRAIGHT_V_REF 那段）。
            yaw_off = math.atan2(STRAIGHT_LAT_K * lat_ctrl, STRAIGHT_V_REF)
            yaw_off = max(-STRAIGHT_HEAD_MAX,
                          min(STRAIGHT_HEAD_MAX, yaw_off))
            # 收尾：限制"允许的修正角上限"，不是把修正量整体乘小。
            # 小的照修、大的不许自作聪明；末端不会被 1cm 横偏推着斜走一路。
            cap = STRAIGHT_HEAD_MAX * (STRAIGHT_TAPER_FLOOR
                                       + (1.0 - STRAIGHT_TAPER_FLOOR) * tail_k)
            yaw_off = max(-cap, min(cap, yaw_off))
            yaw_des = ax - sgn * yaw_off

            # 航向误差 = 车头现在离"该有的朝向"差多少。
            # 颠簸冲击直接体现在这一项里，所以扳直是这一项在干活；
            # 横向偏差那一项负责把车拉回轴线，两者叠加，各管一件事。
            head_err = wrap_pi(yaw_des - p[2])
            w_cmd = STRAIGHT_YAW_K * head_err
            # 末端角速度上限也收窄：最后 10cm 不需要 11.5°/s 的余量，
            # 有那么多余量它就拿去摆了。0.10 仍够修 5° 的航向偏差。
            w_lim = STRAIGHT_W_END + (STRAIGHT_W_MAX - STRAIGHT_W_END) * tail_k
            w_cmd = max(-w_lim, min(w_lim, w_cmd))

            # 输出侧死区：吃掉 scan_loc 那 0.33° 的航向抖动
            # （×YAW_K=3 就是 0.017 rad/s 的常驻噪声），否则末端一直嗡。
            if abs(w_cmd) < STRAIGHT_W_DEAD:
                w_cmd = 0.0

            # 舵角上限：把 w 按底盘真实几何换回舵角再卡一次。
            # 爬行 v=0.03 时任何 w 都是大舵角（w=0.10 -> 可见内轮 40°），
            # 收尾那 8cm 车还在挪、轮子已经横过来了，看着就是"拐一下"。
            # 按 12° 反解：w <= |v| / 1.32，爬行时只剩 0.023 rad/s。
            if STRAIGHT_STEER_R > 0:
                cap_w = abs(v) / STRAIGHT_STEER_R
                w_cmd = max(-cap_w, min(cap_w, w_cmd))

            # 一阶低通：把 map 配准的残余抖动挡在舵角之前，别原样放大出去
            w_f += STRAIGHT_W_FILTER * (w_cmd - w_f)

            max_lat = max(max_lat, abs(lat))
            max_dev = max(max_dev, abs(math.degrees(head_err)))

            cmd = Twist()
            cmd.linear.x = sgn * v
            cmd.linear.y = 0.0
            cmd.angular.z = w_f
            self.pub.publish(cmd)
            rate.sleep()

        self._stop()
        p1 = fb.get(0.05) or p0
        wx, wy = p1[0] - p0[0], p1[1] - p0[1]
        done = sgn * (c * wx + s * wy)
        lat = -s * (p1[0] - lx) + c * (p1[1] - ly)
        head = math.degrees(wrap_pi(p1[2] - ax))
        rospy.loginfo("%s%s：%.3f/%.3fm，横向偏 %+.3fm（峰值 %.1fcm），"
                      "朝向偏 %+.1f°（过程中最大纠偏角 %.1f°）",
                      word, '完成' if ok else '未到位', done, d, lat,
                      max_lat * 100, head, max_dev)
        if line is not None:
            # 说清楚"回到线上了多少"，否则用户只看到一个横偏数字，
            # 分不清是本来就在线上、还是被拉回来了。
            rospy.loginfo("      离线 %.1fcm -> %.1fcm", lat0 * 100, lat * 100)
        # 到位了但还横着差一截 / 车头没正，交给上层决定怎么补
        # （static_nav 用一次短横移补横向，比再来一遍直行干净）
        self.last_lat = lat
        self.last_head = math.radians(head)
        if ok and abs(lat) > STRAIGHT_LAT_OK:
            rospy.logwarn("      横向还差 %.1fcm（>%.1fcm），收尾补一下",
                          abs(lat) * 100, STRAIGHT_LAT_OK * 100)
        return ok


class Rotator(BaseMover):
    """原地慢转，把车头对齐到某个绝对朝向。

    只做小角度（默认最多 12°），超过就报错不转 —— 大幅甩头正是要避免的。

    ⚠ 闭环原来用 odom 的相对角，2026-11-23 16:14 实车翻车了：
    「车头对齐轴向：转 0.9°」→ 3 秒后 odom 说「剩余 0.8°」，可 scan_loc 那
    10 秒里记的是 -148.1° → -139.2° → -133.0°，**车真转了 15°，x/y 一点没
    动**。纯旋转 + odom 只报 0.1° = 典型指纹：ranger 驱动 SPINNING 分支的
    UpdateOdometry 拿的是固件上报的 angular_velocity，而实车三秒该转 5.9°
    只报 0.1°（约 1:60），闭环等于没闭，发出去的 w 一直按初始 err 算，
    车就匀速转到被 along() 的 10° 判据拦下为止 —— 现场看到的就是
    「直行有时候失败」，而"有时候"取决于那一下要不要转、转多少。

    所以这里改成 **map 闭环**（scan_loc 静止抖动实测只有 ±0.2°），并且：
      · 转动过程带「超转保护」：转过目标 +AXIS_ALIGN_OVER 度立刻急停；
      · 残差连续 15 帧不下降（map 冻结 / 车卡住）就退出，不死等；
      · 停稳 0.35s 再复测，残差仍大就补一轮（最多 AXIS_ALIGN_ROUNDS 轮）；
      · 收敛不了返回 False，交给调用方报错，不再硬转下去。
    """

    def to(self, yaw_target, max_deg=None, map_src=None):
        lim = AXIS_ALIGN_MAX if max_deg is None else math.radians(max_deg)
        if map_src is None:
            map_src = PoseSource('map')
        cur = map_src.get(1.0)
        if cur is None:
            rospy.logerr("拿不到 map 位姿，无法判断车头相对轴向的偏差")
            return False
        err = wrap_pi(yaw_target - cur[2])
        if abs(err) > lim:
            rospy.logerr("车头偏离轴向 %.1f°（上限 %.0f°），不自动转，请先把车摆正",
                         math.degrees(err), math.degrees(lim))
            return False
        if abs(err) < AXIS_ALIGN_TOL:
            rospy.loginfo("车头已对准轴向（差 %.1f°），不用转", math.degrees(err))
            return True

        rospy.loginfo("车头对齐轴向：转 %.1f°（慢转 · map 闭环）",
                      -math.degrees(err))
        for i in range(AXIS_ALIGN_ROUNDS):
            if self._one_round(yaw_target, map_src,
                               wide=(i == 0)):
                return True
        p = map_src.get(1.0)
        resid = float('nan') if p is None else math.degrees(
            wrap_pi(yaw_target - p[2]))
        rospy.logerr("车头对齐没收敛：还差 %.1f°，停止转动（需要人工摆车，"
                     "或查 odom 角速度 / scan_loc 是否正常）", resid)
        return False

    def _one_round(self, yaw_target, map_src, wide=True):
        """转一轮。

        wide=True 是首轮，允许一点过冲（map 有 0.1~0.2s 延迟，纯比例控制
        必然冲过一点点再回来）；第二轮收紧，避免来回摆。
        """
        p = map_src.get(1.0)
        if p is None:
            return False
        err0 = wrap_pi(yaw_target - p[2])
        if abs(err0) < AXIS_ALIGN_TOL:
            return True
        cap = abs(err0) + math.radians(AXIS_ALIGN_OVER if wide else 2.5)
        rate = rospy.Rate(20)
        t0 = time.time()
        last = err0
        still = 0
        while (not rospy.is_shutdown() and not STOP.is_set()
               and time.time() - t0 < 12.0):
            ps = map_src.get_stamped(0.05, quiet=True)
            if ps is None:
                rate.sleep()
                continue
            e = wrap_pi(yaw_target - ps[2])
            if abs(e) < AXIS_ALIGN_TOL:
                break
            turned = abs(wrap_pi(e - err0))
            if turned > cap:
                rospy.logerr("转动失控：目标 %.1f°，已过 %.1f°（上限 %.1f°），急停",
                             math.degrees(err0), math.degrees(turned),
                             math.degrees(cap))
                break
            # 残差不再下降 = 车没动 / map 冻了，别把 12 秒耗完
            if abs(e) > abs(last) - math.radians(0.02):
                still += 1
                if still >= 15:
                    rospy.logwarn("车头残差 %.1f° 连续 0.75s 不下降，停止转动",
                                  math.degrees(e))
                    break
            else:
                still = 0
            last = e
            w = max(-AXIS_ALIGN_W, min(AXIS_ALIGN_W, 2.2 * e))
            cmd = Twist()
            cmd.angular.z = w
            self.pub.publish(cmd)
            rate.sleep()
        self._stop()
        # 惯性还在转：停稳再量，否则量到的是"正在转过头的瞬间"
        rospy.sleep(0.35)
        p2 = map_src.get(1.0)
        if p2 is None:
            return False
        resid = wrap_pi(yaw_target - p2[2])
        rospy.loginfo("车头对齐轴向：剩余 %.1f°", math.degrees(resid))
        return abs(resid) < math.radians(1.5)


# ---------------------------------------------------------------- 让障
class LineWalker(object):
    """沿一条线走，被挡就横移让开，再回到原线继续（L1 反应式）。

    它不做全局规划，只解决"这一趟路上临时多了个东西"。真正绕路交给
    grid_planner 的栅格 A*；这里负责 A* 兜不住的三件事：

        1) 规划好的路走到一半，被临时堆放挡住
        2) 地图上本来就没有的东西（没建进图的货架、人、手推车）
        3) A* 压根规划不通时，至少还能绕开一个箱子

    做法和现场人工一样：量左右净距 -> 往空的那侧挪一小步 -> 接着走原线。

    三个边界（都是踩过的坑）：
      · 探测半径必须 8m。借 _clear_ahead 的默认 3m 时，侧向一眼望到 4~5m
        外的墙，全是"没数据"，看着像两边都堵死，于是永远不让。
      · 四角全 None 不能盲目让：可能是真空旷，也可能是贴太近落进 0.6m
        盲区，这两种在激光数据上分不出来，宁可不动等人来看。
      · 让开之后必须沿**原来那条线**继续（line=出发位置）。不传 line 就是
        沿"偏了的平行线"一直走 —— 绕过去是为了过去，不是为了换一条路。
    """

    def __init__(self, straight, shift=None, map_src=None, avoid=True,
                 side_step=None, side_need=None, side_budget=None,
                 tries=None):
        self.straight = straight
        self.shift = shift
        self.map_src = map_src
        self.avoid = avoid
        self.side_step = SIDE_STEP if side_step is None else side_step
        self.side_need = SIDE_NEED if side_need is None else side_need
        self.side_budget = SIDE_BUDGET if side_budget is None else side_budget
        self.tries = AVOID_TRIES if tries is None else tries
        self.lat_used = 0.0     # 本段累计让开量（带符号，用来卡 budget）

    def reset(self):
        """每段开头清零。budget 是"一段内"的上限；跨段累计会让车一路往
        同一侧漂出去，走几段就偏出通道了。"""
        self.lat_used = 0.0

    def clear(self, deg, max_r=8.0):
        """车体系某个角度的净距（中位数）。None = 这个方向没有有效回波。

        用 max_r=8.0 而不是默认 3.0：侧向经常一眼望到 4~5m 外的墙，
        按 3.0 截断会全是"没数据"，看起来像两边都堵死，白白不让。
        注意 range_min=0.6，贴到 0.6m 以内的东西是看不见的（不是没有），
        所以"没有回波"不能直接当成"空旷"，见 sidestep 的处理。
        """
        if self.straight is None or self.straight.scan is None:
            return None
        try:
            return self.straight._clear_ahead(math.radians(deg), max_r=max_r)
        except Exception:
            return None

    def ahead(self, deg=0.0):
        """行进方向净距，阈值用 3m。给外部判断"是不是真被挡了"。"""
        return self.clear(deg, max_r=3.0)

    def blocked(self, fwd=True, need=None):
        """行进方向是不是真被挡住（净距 < need）。None 净距算"不知道"，不算挡。"""
        need = STRAIGHT_SAFE if need is None else need
        clr = self.ahead(0.0 if fwd else 180.0)
        return clr is not None and clr < need

    def sidestep(self, fwd, tag=''):
        """被挡时往更空的一侧让开一小步。返回 False = 不让（两侧都太窄）。"""
        if self.shift is None:
            return False
        if abs(self.lat_used) + self.side_step > self.side_budget:
            rospy.logwarn("  %s本段已让开 %.2fm，到上限 %.2fm，不再让",
                          tag, abs(self.lat_used), self.side_budget)
            return False

        # 车体 y 正方向 = 左。取 55/75/95/115 四个角的**最大值**：
        # 只看 90° 会被门框、柱子这种局部凸起骗掉。
        best = []
        for sgn, name in ((-1.0, '右'), (1.0, '左')):
            clr = None
            for deg in (55, 75, 95, 115):
                v = self.clear(sgn * deg)
                if v is not None and (clr is None or v > clr):
                    clr = v
            best.append((clr, sgn, name))
        best.sort(key=lambda x: -(x[0] if x[0] is not None else -1.0))
        clr, sgn, name = best[0]

        if clr is None:
            # 四个角全都没有回波。可能是真空旷，也可能是贴得太近落在 0.6m
            # 盲区里 —— 这两种在数据上分不出来，宁可不动，等人来看。
            rospy.logwarn("  %s两侧都没有回波（可能贴太近，<0.6m 盲区），不盲目让",
                          tag)
            return False
        if clr < self.side_need:
            rospy.logwarn("  %s两侧都太窄（最空 %.2fm < %.2fm），不让",
                          tag, clr, self.side_need)
            return False

        # 留车身余量，剩下的才是可让空间
        step = max(0.15, min(self.side_step, clr - SIDE_MARGIN))
        rospy.loginfo("  %s让障：往%s横移 %.2fm（该侧净距 %.2fm）",
                      tag, name, step, clr)
        if not self.shift.run(0.0, sgn * step):
            rospy.logwarn("  %s横移让障没走成", tag)
            return False
        self.lat_used += sgn * step
        return True

    def to_along(self, u_total, ax, tag='', line=None):
        """沿轴向走 u_total（带符号），被挡就横移让开再接着走。

        进度用 map 位姿对**出发时**的投影算，所以让开之后再进来，剩余距离
        仍然是准的（横移垂直于轴，不改变沿轴进度）。原来的写法直接
        straight.along(剩余) 每次从新位置起算，让一次就会多走一截。

        横向参考线默认取出发位置；调用方有更权威的参考点（比如 A 点）就传
        line。让障横移之后车是偏在一边的，不传 line 就会沿"偏了的平行线"
        一直走到底 —— 让开是为了过去，不是为了换一条路走。
        """
        p0 = self.map_src.get(0.5) if self.map_src is not None else None
        if p0 is None:
            rospy.logerr("%s 拿不到 map 位姿", tag)
            return False
        ref = (p0[0], p0[1]) if line is None else (line[0], line[1])
        c, s = math.cos(ax), math.sin(ax)

        for attempt in range(self.tries + 1):
            p = self.map_src.get(0.5)
            if p is None:
                return False
            done = c * (p[0] - p0[0]) + s * (p[1] - p0[1])
            remain = u_total - done
            if abs(remain) < STRAIGHT_TOL:
                return True
            if STOP.is_set():
                return False

            if self.straight.along(remain, ax, map_src=self.map_src, line=ref):
                return True
            if STOP.is_set():
                return False
            if not self.avoid or self.shift is None:
                return False

            # 只有"行进方向真的被挡"才让。超时、tf 断、冲过头这类失败
            # 横移解决不了，让了反而乱走。
            clr = self.ahead(0.0 if remain > 0 else 180.0)
            if clr is None or clr >= STRAIGHT_SAFE:
                rospy.logwarn("  %s直行失败但不是被挡（净距 %s），不自动让障",
                              tag, '无数据' if clr is None else '%.2fm' % clr)
                return False
            if attempt >= self.tries:
                rospy.logwarn("  %s让了 %d 次还是被挡（净距 %.2fm），放弃",
                              tag, attempt, clr)
                return False
            if not self.sidestep(remain > 0, tag):
                return False
        return False


# ---------------------------------------------------------------- 导航
class Navigator(object):
    """封装 move_base 的 action 客户端，同步等结果。"""

    def __init__(self):
        import actionlib
        from move_base_msgs.msg import MoveBaseAction
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        if not self.client.wait_for_server(rospy.Duration(20)):
            raise RuntimeError('move_base action server 20 秒内没出现')
        # 全局规划器的规划服务（不带目标、不动车），用来提前问"这一点能不能到"
        self.plan_srv = None
        if GetPlan is not None:
            try:
                rospy.wait_for_service('/move_base/GlobalPlanner/make_plan',
                                       timeout=3.0)
                self.plan_srv = rospy.ServiceProxy(
                    '/move_base/GlobalPlanner/make_plan', GetPlan)
            except Exception:
                rospy.logwarn("没有 GlobalPlanner/make_plan 服务，"
                              "跳过开跑前的可达性检查")

    def can_plan(self, x0, y0, gx, gy, tolerance=0.30):
        """问全局规划器：从 (x0,y0) 到 (gx,gy) 有没有解。

        只做计算，不发目标、不动车。没有服务时返回 None（不知道）。
        """
        if self.plan_srv is None or GetPlanRequest is None:
            return None
        req = GetPlanRequest()
        req.start.header.frame_id = 'map'
        req.start.pose.position.x = x0
        req.start.pose.position.y = y0
        req.start.pose.orientation.w = 1.0
        req.goal.header.frame_id = 'map'
        req.goal.pose.position.x = gx
        req.goal.pose.position.y = gy
        req.goal.pose.orientation.w = 1.0
        req.tolerance = tolerance
        try:
            resp = self.plan_srv(req)
        except Exception as e:
            rospy.logwarn_throttle(5.0, "规划服务调用失败：%s", e)
            return None
        return len(resp.plan.poses) > 0

    def go(self, x, y, yaw, timeout=NAV_TIMEOUT, tag=''):
        from move_base_msgs.msg import MoveBaseGoal
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = 'map'
        g.target_pose.header.stamp = rospy.Time.now()
        g.target_pose.pose.position.x = x
        g.target_pose.pose.position.y = y
        qx, qy, qz, qw = quat_of(yaw)
        g.target_pose.pose.orientation.x = qx
        g.target_pose.pose.orientation.y = qy
        g.target_pose.pose.orientation.z = qz
        g.target_pose.pose.orientation.w = qw

        rospy.loginfo("%s 发目标 (%.2f, %.2f, %.0f°)", tag, x, y, math.degrees(yaw))
        self.client.send_goal(g)
        if not self.client.wait_for_result(rospy.Duration(timeout)):
            rospy.logwarn("%s 超时 %.0fs，取消", tag, timeout)
            self.client.cancel_goal()
            return False
        st = self.client.get_state()
        ok = (st == 3)      # SUCCEEDED
        rospy.loginfo("%s 结果: state=%d %s", tag, st, '成功' if ok else '失败')
        return ok

    def cancel(self):
        try:
            self.client.cancel_all_goals()
        except Exception:
            pass


# ---------------------------------------------------------------- 执行
class Runner(object):

    def __init__(self, mission, dry_run=False, speed=0.18, no_delay=False,
                 goto_start=False, use_nav=False, blind=False, fix_start=True):
        self.m = mission
        self.dry = dry_run
        self.speed = speed
        self.no_delay = no_delay
        self.goto_start = goto_start
        # 起步先回 A（默认开）。关掉的话车在哪就从哪走，A→B 会变成
        # "一条跟正确路径平行、偏了起步偏差的线"。
        self.fix_start = fix_start
        # 总闸：False 表示"压根不许用 move_base"，A->B 全走闭环直行（默认）。
        # True（--nav）才恢复导航，且段内写 "nav": false 仍然可以单段退回直行。
        self.use_nav = use_nav
        self.nav_default = use_nav      # 段里没写 nav 时的默认
        self.blind = blind
        # 单步执行的运行时状态：{段号: {'u_act': 实际直行距离, 'v': 横移量}}
        self.rt = {}
        self.nav = None
        self.shift = None
        self.straight = None
        self.rot = None
        self.walker = None
        self.map_src = None

    def setup(self):
        if self.dry:
            return True
        # move_base 起不来不该连累 rect_round（它只有 A->B 才用导航），
        # 拿不到就退化成闭环直行，别整段任务直接崩。
        try:
            self.nav = Navigator()
        except Exception as e:
            rospy.logwarn("move_base 不可用（%s），A->B 退回闭环直行", e)
            self.nav = None
        # map_src 要先建：Shifter 用它做"停稳后残差复核"
        self.map_src = PoseSource('map')
        self.straight = Straight()
        self.rot = Rotator()
        # 直行起步发现车头歪 >6° 时，along() 会用这个 rot 先摆正再走
        self.straight.rot = self.rot
        # 横移中途修正要用 straight（前后挪）和 rot（摆正），一起给它
        self.shift = Shifter(map_src=self.map_src,
                             straight=self.straight, rot=self.rot)
        # 直行腿的让障：同一个 LineWalker，和 static_nav 共用一份实现
        self.walker = LineWalker(self.straight, self.shift, self.map_src)

        # tf 缓冲刚建出来是空的：map -> odom -> base_link 得收齐一两帧才查得到。
        # 之前这里不等，第一段只给 0.3s，赶上冷启动就「拿不到 map 位姿」跳过。
        rospy.loginfo("等 map -> base_link 的 tf ...")
        p = self.map_src.wait(15.0)
        if p is None:
            rospy.logerr("等了 15 秒还是拿不到 map -> base_link，先查这三样：")
            rospy.logerr("  1) 地图在不在：rostopic echo /map -n1")
            rospy.logerr("  2) 定位在不在：rosnode list | grep scan_loc"
                         "（map->odom 是它发的，没起就没有 map 系）")
            rospy.logerr("  3) 底盘 tf：rosrun tf tf_echo odom base_link")
            rospy.logerr("scan_loc 起着但没输出 map->odom，看它的日志里有没有"
                         "「全局定位成功」——没有就是匹配失败")
            return False
        rospy.loginfo("tf 就绪：map 系 (%.2f, %.2f)，朝向 %.0f°",
                      p[0], p[1], math.degrees(p[2]))
        return True

    def _square_up(self, ax, tag=''):
        """横移之前必须先摆正车头，否则就是斜着平移一整段。

        返回 False 说明偏得太多（>12°）转不回来，得人来摆车。
        """
        if self.dry or self.map_src is None:
            return True
        p = self.map_src.get(1.0)
        if p is None:
            rospy.logwarn("    拿不到 map 位姿，跳过摆正")
            return True
        err = wrap_pi(ax - p[2])
        if abs(err) < math.radians(1.0):
            rospy.loginfo("    %s车头正（偏 %+.1f°）", tag, math.degrees(err))
            return True
        rospy.loginfo("    %s车头偏 %+.1f°，先摆正", tag, math.degrees(err))
        return self.rot.to(ax, map_src=self.map_src)

    def _return_to(self, px, py, ax, tag='回 A', max_off=None):
        """把车搬回 (px, py) 并摆正到 ax。返回 True=已在/已搬回。

        为什么单独做这一步：do_rect_round 的 u 只取 B 在轴上的投影，
        (B - 车) 的横向分量被丢掉了。车在 A 旁边 20cm 起步，整段就沿一条
        偏 20cm 的平行线走，到 B 也偏 20cm，收尾再挪一次 —— 现场看就是
        "一路都有固定偏差"。与其指望 6° 的纠偏量慢慢拉回来（15cm 要好几米），
        不如起步前用一次短横移 + 一次短直行搬回去，两秒钟的事。

        偏差上限 max_off（默认 START_FIX_MAX=0.5m）：超过就不搬。绝大多数
        情况是"车还在 B 没回 A"或者点位标错，这时候硬搬会跑出计划外的一大段，
        不如报错让人判断。网页上的「回 A」按钮显式把 max_off 放宽到单次上限，
        用于"车停在 C、想从头再来"。
        """
        if self.dry or self.map_src is None:
            return True
        if max_off is None:
            max_off = START_FIX_MAX
        p = self.map_src.get(1.0)
        if p is None:
            rospy.logwarn("    %s：拿不到 map 位姿，偏差没量，直接走", tag)
            return True

        c, s = math.cos(ax), math.sin(ax)
        dx, dy = px - p[0], py - p[1]
        off = math.hypot(dx, dy)
        head = math.degrees(wrap_pi(ax - p[2]))

        if off <= START_FIX_TOL and abs(head) <= 1.5:
            rospy.loginfo("    %s：已在目标（差 %.1fcm，车头 %+.1f°）",
                          tag, off * 100, head)
            return True

        du = c * dx + s * dy
        dv = -s * dx + c * dy
        rospy.loginfo("    %s：车不在目标点 —— 差 %.1fcm（沿轴 %+.2f / 侧向 %+.2f），"
                      "车头 %+.1f°", tag, off * 100, du, dv, head)

        if off > max_off:
            rospy.logerr("    %s：偏差 %.2fm 超过 %.2fm，不自动搬。"
                         "先点「倒车回 A」，或用这段的「回 A」按钮把车搬过去"
                         "（点位标错了的话，两种都搬不正）", tag, off, max_off)
            return False
        if abs(head) > math.degrees(AXIS_ALIGN_MAX):
            rospy.logerr("    %s：车头偏 %.1f°（上限 %.0f°），先手动摆正再跑",
                         tag, head, math.degrees(AXIS_ALIGN_MAX))
            return False

        for i in range(START_FIX_TRIES + 1):
            if STOP.is_set():
                return False
            p = self.map_src.get(0.5)
            if p is None:
                return False
            dx, dy = px - p[0], py - p[1]
            if math.hypot(dx, dy) <= START_FIX_TOL:
                break
            du = c * dx + s * dy
            dv = -s * dx + c * dy

            self._square_up(ax, tag)
            if abs(dv) >= START_FIX_MIN_STEP:
                rospy.loginfo("    %s：横移 %+.2fm 回线", tag, dv)
                if not self.shift.run(0.0, dv):
                    rospy.logwarn("    %s：横移没走成，先按现在的偏差走", tag)
                    return False
            # 横移会带着一点车头偏，重新量一次沿轴量再补
            p = self.map_src.get(0.5)
            if p is None:
                return False
            du = c * (px - p[0]) + s * (py - p[1])
            if abs(du) >= START_FIX_MIN_STEP:
                rospy.loginfo("    %s：沿轴 %+.2fm 回目标", tag, du)
                if not self.straight.along(du, ax, map_src=self.map_src,
                                           line=(px, py)):
                    rospy.logwarn("    %s：直行没走成，先按现在的偏差走", tag)
                    return False

        end = self.map_src.get(0.5)
        if end is not None:
            rest = math.hypot(px - end[0], py - end[1])
            (rospy.logwarn if rest > 2 * START_FIX_TOL else rospy.loginfo)(
                "    %s：现在离目标 %.1fcm", tag, rest * 100)
        self._square_up(ax, tag + '后')
        return True

    def _axis_rad(self, step=None):
        """取道路轴向（弧度）。段里写了就用段的，否则用任务级的。"""
        deg = None
        if step is not None and 'axis_deg' in step:
            deg = step['axis_deg']
        elif self.m.data.get('axis'):
            deg = self.m.data['axis'].get('deg')
        return None if deg is None else math.radians(deg)

    def _run_retrace(self, args, tag):
        cmd = [sys.executable, RETRACE] + args
        rospy.loginfo("%s 执行: %s", tag, ' '.join(args))
        if self.dry:
            return 0
        p = subprocess.Popen(cmd)
        while p.poll() is None and not rospy.is_shutdown():
            rospy.sleep(0.2)
        if rospy.is_shutdown():
            p.terminate()
            return -1
        return p.returncode

    def do_nav_round(self, idx, step):
        traj = step['traj']
        sx, sy, syaw = step['start']
        ex, ey, eyaw = step['end']

        if self.nav is None and not self.dry:
            rospy.logerr("这段整段靠 move_base，但它没起来，跳过")
            return False

        rospy.loginfo("=" * 58)
        rospy.loginfo("第 %d 段：导航去 (%.2f, %.2f) 然后倒车回", idx,
                      ex, ey)

        # 1. 默认就地开录：车在哪就从哪开始，倒车也回这里。
        #    循环跑的时候不会每轮都白跑一趟回起点。
        #    想恢复旧行为：run 加 --goto-start，或在这一段写 "skip_goto": false。
        skip = step.get('skip_goto', not self.goto_start)
        cur = None if self.dry else self.map_src.get(1.0)
        if skip:
            if cur is not None:
                rospy.loginfo("    就地开录（距设定起点 %.2fm，不回起点）",
                              math.hypot(cur[0] - sx, cur[1] - sy))
            else:
                rospy.loginfo("    就地开录（不回起点）")
        elif cur is not None:
            dist = math.hypot(cur[0] - sx, cur[1] - sy)
            rospy.loginfo("    当前位置距起点 %.2fm", dist)
            if dist > GOTO_TOL:
                if not self.nav.go(sx, sy, syaw, timeout=NAV_TIMEOUT, tag='[去起点]'):
                    rospy.logwarn("    去起点失败，这段跳过")
                    return False
        elif not self.dry:
            rospy.logwarn("    拿不到 map 位姿，直接开始记录（起点可能有偏差）")

        # 2. 起 record，后台采点
        rec = [RETRACE, 'record', '--name', traj, '--until-done']
        if self.dry:
            rospy.loginfo("    [dry] 会启动 %s", ' '.join(rec))
        else:
            rospy.loginfo("    开始记录轨迹 -> %s", traj)
            p = subprocess.Popen([sys.executable] + rec)
            rospy.sleep(2.0)          # 等 TF 和订阅就绪
            if p.poll() is not None:
                rospy.logerr("    记录进程启动即退出（TF 没起来？），中止")
                return False

        # 3. 发终点目标
        ok = True
        if self.dry:
            rospy.loginfo("    [dry] 会导航到 (%.2f, %.2f)", ex, ey)
        else:
            ok = self.nav.go(ex, ey, eyaw, timeout=NAV_TIMEOUT, tag='[去终点]')
            # 等 record 收到状态变化后自己退出
            t0 = time.time()
            while p.poll() is None and time.time() - t0 < 15.0:
                rospy.sleep(0.2)
            if p.poll() is None:
                rospy.logwarn("    记录进程没自己退出，手动结束")
                p.terminate()
            rc = p.wait()
            rospy.loginfo("    记录结束 rc=%d", rc)

        if not ok:
            rospy.logwarn("    导航没成功，仍尝试倒车回来（轨迹可能有缺失）")

        # 4. 沿原路倒车
        rospy.loginfo("    开始沿原路倒车（到点容差 %.2fm）", REVERSE_STOP_DIST)
        rc = self._run_retrace(
            ['reverse', '--name', traj, '--speed', str(self.speed),
             '--stop-dist', str(REVERSE_STOP_DIST),
             '--approach-dist', str(REVERSE_APPROACH)],
            '[倒车]')
        if rc != 0:
            rospy.logwarn("    倒车返回码 %s", rc)
        else:
            cur = None if self.dry else self.map_src.get(1.0)
            if cur is not None:
                gap = math.hypot(cur[0] - sx, cur[1] - sy)
                (rospy.logwarn if gap > GOTO_TOL else rospy.loginfo)(
                    "    倒车结束，距设定起点 %.2fm%s", gap,
                    '' if gap <= GOTO_TOL
                    else '（下一段的起点会从这里算，不是设定起点）')
        return rc == 0

    def do_shift(self, idx, step):
        tx, ty = step['to']
        rospy.loginfo("=" * 58)
        rospy.loginfo("第 %d 段：平移到 (%.2f, %.2f)", idx, tx, ty)

        if self.dry:
            rospy.loginfo("    [dry] 会在运行时换算成车体系位移")
            return True

        cur = self.map_src.get(1.0)
        if cur is None:
            rospy.logwarn("    拿不到 map 位姿，跳过平移")
            return False
        dxw, dyw = tx - cur[0], ty - cur[1]
        c, s = math.cos(cur[2]), math.sin(cur[2])
        dxb = c * dxw + s * dyw
        dyb = -s * dxw + c * dyw
        rospy.loginfo("    车体系位移 (%.3f, %.3f) 共 %.3fm",
                      dxb, dyb, math.hypot(dxb, dyb))
        # target_xy 只给 Shifter 停稳后做 map 复核（打日志），不参与闭环
        return self.shift.run(dxb, dyb, target_xy=(tx, ty))

    # ---- 正交模式：直行 / 后退 / 横移 ----
    def _reachable_goal(self, cur, ax, gx, gy):
        """B 点常常点在墙 / 货架边上，落进膨胀区里全局规划器就"无解"。

        沿"从目标往车这边"的方向逐段往回缩，找到第一个规划得通的点。
        返回 (x, y, 缩了多少)；一个都到不了返回 None。
        没有规划服务（探测不了）就原样返回，交给 move_base。
        """
        if self.nav is None or cur is None:
            return gx, gy, 0.0
        c, s = math.cos(ax), math.sin(ax)
        back = 0.0
        while back <= NAV_GOAL_BACKOFF_MAX + 1e-6:
            tx, ty = gx - c * back, gy - s * back
            ok = self.nav.can_plan(cur[0], cur[1], tx, ty)
            if ok is None:
                return gx, gy, 0.0
            if ok:
                return tx, ty, back
            back += NAV_GOAL_BACKOFF
        return None

    def do_rect_round(self, idx, step, phase=None):
        """往返 + 换道：A 直行到 B -> 倒车回 A -> 从 A 横移到 C。

            A ──① 直行 u──> B
            ↑                │
            └──② 倒车 u──────┘
            │
            └──③ 横移 v──> C

        车停在 C，车头朝向从头到尾不变（还是轴向）。横移走 PARALLEL
        （舵角 89°），回程靠倒车，整段一次掉头都没有。

        u 取 B 在轴上的投影长度，v 取 C 相对 A 的横向偏移 —— 所以 B 点
        不用点得特别准，它只决定走多远；C 决定换到哪条通道。

        三段三种走法：
            ① A->B   闭环直行（默认），横向 + 航向双闭环，颠簸会自己扳回来
                     加 --nav 才用 move_base 导航（能绕障）
            ② B->A   倒车，按①实际走了多远倒回来（不是按计划值）
            ③ A->C   横移，PARALLEL 舵角 89°，纯侧移
        """
        ax = self._axis_rad(step)
        if ax is None:
            rospy.logerr("没有道路轴向：先跑 python3 mission.py pick-axis --name %s",
                         self.m.name)
            return False

        ex, ey = step['end'][0], step['end'][1]
        tgt = step.get('to', step['end'])
        tx, ty = tgt[0], tgt[1]
        rospy.loginfo("=" * 58)
        rospy.loginfo("第 %d 段：往返换道，A -> B(%.2f, %.2f) -> 回 A -> C(%.2f, %.2f)",
                      idx, ex, ey, tx, ty)

        if self.dry:
            cur = (step['start'][0], step['start'][1])
        else:
            cur = self.map_src.get(1.0)
            if cur is None:
                rospy.logwarn("    拿不到 map 位姿，跳过")
                return False

        c, s = math.cos(ax), math.sin(ax)

        # ---- 起步先回 A ----
        # 只在①要开始时搬：② 是从 B 倒车回 A，车本来就该在 B。
        # 回 A 之后 u 才是"从 A 到 B 的真实沿轴距离"，而不是"从车当前位置"。
        a_x, a_y = step['start'][0], step['start'][1]

        # 显式"回 A"（网页 段N 的「回 A」按钮）：不管偏多远都搬回去 + 摆正。
        # 车做完一段停在 C、想从头再来时用这个，别指望按①自动跑回去。
        if phase == 'home':
            return self._return_to(a_x, a_y, ax, tag='回 A',
                                   max_off=RETURN_A_MAX)

        if not self.dry and phase in (None, 'fwd') and self.fix_start:
            if not self._return_to(a_x, a_y, ax):
                return False
            cur = self.map_src.get(1.0) or cur

        u = c * (ex - cur[0]) + s * (ey - cur[1])      # B 的沿轴分量
        v = -s * (tx - cur[0]) + c * (ty - cur[1])     # C 的垂直轴分量

        if abs(v) <= RECT_OFF_TOL:
            v = 0.0

        rospy.loginfo("    轴向 %.0f°：%s %.2fm，%s %.2fm，横移 %+.2fm%s",
                      math.degrees(ax),
                      ('导航' if (self.use_nav
                                  and step.get('nav', self.nav_default)
                                  and u > 0.05)
                       else ('直行' if u >= 0 else '后退')), abs(u),
                      '后退' if u >= 0 else '直行', abs(u),
                      v,
                      '' if abs(v) > 1e-6 else '（横向偏移小于 %.0fcm，忽略）'
                      % (RECT_OFF_TOL * 100))

        # 轴向定成 AC 的话，A->B 会被整个投影到垂直方向：直行≈0，
        # 车几乎原地不动，横移也接近 0。一看 A、B 实际有一大截就必须拦。
        ab_len = math.hypot(ex - cur[0], ey - cur[1])
        if abs(u) < 0.15 and ab_len > 0.30:
            rospy.logerr("A 到 B 实际有 %.2fm，但沿轴向的直行分量只有 %.2fm —— "
                         "轴向和 AB 垂直了，十有八九是定成了 A->C。"
                         "轴向要取 A->B（车头前进方向），先重跑 pick-axis",
                         ab_len, abs(u))
            return False

        # 轴上的拐角点：B 点是手点的，可能偏轴，取它在轴上的投影
        b_x, b_y = cur[0] + c * u, cur[1] + s * u
        stop_w = (cur[0] - s * v, cur[1] + c * v)

        # dry-run 时没建 Navigator，但计划要照实际意图打印（能不能导航看 use_nav）
        want_nav = (self.use_nav and step.get('nav', self.nav_default)
                    and u > 0.05 and (self.dry or self.nav is not None))
        rospy.loginfo("    走法：① A->B %s  ② 倒车回 A  ③ 横移",
                      '导航（move_base）' if want_nav else '闭环直行')

        if self.dry:
            seq = []
            if want_nav:
                seq.append('导航 %.2f（B 拐角 %.2f, %.2f）' % (abs(u), b_x, b_y))
            elif abs(u) >= 1e-3:
                seq.append('%s %.2f' % ('直行' if u > 0 else '后退', abs(u)))
            if abs(u) >= 1e-3:
                seq.append('%s %.2f（回 A）' % ('后退' if u > 0 else '直行', abs(u)))
            if abs(v) >= 1e-3:
                seq.append('横移 %+.2f' % v)
            rospy.loginfo("    [dry] %s", ' -> '.join(seq))
            rospy.loginfo("    [dry] 落点 (%.2f, %.2f)", stop_w[0], stop_w[1])
            return True

        # 单步执行开关：phase=None 跑整段（命令行），'fwd'/'back'/'shift'
        # 只跑其中一段（网页端逐步点按钮用）。跑完①要把实际走过的距离记下来，
        # 因为那时车已经停在 B，下次进来 u 会算成 0，没这个记录就不知道该倒多远。
        do_fwd = phase in (None, 'fwd')
        do_back = phase in (None, 'back')
        do_shift = phase in (None, 'shift')
        rt = self.rt.setdefault(idx, {})
        if phase is not None:
            rospy.loginfo("    [单步] 只做 %s",
                          {'fwd': '① A->B', 'back': '② 倒车回 A',
                           'shift': '③ 横移 A->C'}[phase])
        if phase == 'back' and 'u_act' not in rt:
            rospy.logerr("    还没走过 ① A->B，不知道实际走了多远，无从倒车 —— "
                         "先点「直行到 B」")
            return False

        # 1. 车头先对准轴向（只允许 12° 以内的小修正）
        if do_fwd and not self.rot.to(ax, map_src=self.map_src):
            return False

        # 2. ① A->B：默认闭环直行（自己纠横向和航向偏）；--nav 才走 move_base
        if do_fwd:
            if not want_nav:
                rospy.loginfo("    ① A->B 闭环直行 %.2fm（被挡会横移绕开，"
                              "绕不过就停）", abs(u))
                if abs(u) >= 1e-3:
                    ok = True
                    if self.walker is not None:
                        self.walker.reset()
                        ok = self.walker.to_along(u, ax, tag='①',
                                                  line=(a_x, a_y))
                    else:
                        ok = self.straight.along(u, ax, map_src=self.map_src,
                                                 line=(a_x, a_y))
                    if not ok:
                        return False
            else:
                got = self._reachable_goal(cur, ax, b_x, b_y)
                if got is None:
                    rospy.logerr("    从当前位置到 B 这一带，全局规划器一个点都到不了。"
                                 "先看 rviz 里代价地图：目标是不是整片被膨胀成了致命区？"
                                 "这段停下，不盲走")
                    return False
                gx, gy, back = got
                if back > 1e-6:
                    rospy.logwarn("    目标 (%.2f, %.2f) 规划不通（离墙/货架太近），"
                                  "沿轴往回缩 %.2fm 改到 (%.2f, %.2f)",
                                  b_x, b_y, back, gx, gy)
                rospy.loginfo("    ① A->B 导航：目标 (%.2f, %.2f)，朝向 %.0f°",
                              gx, gy, math.degrees(ax))
                nav_ok = self.nav.go(gx, gy, ax, timeout=NAV_TIMEOUT, tag='[A->B]')
                if not nav_ok:
                    self._square_up(ax, '导航失败后')
                    if not self.blind:
                        rospy.logerr("    A->B 没有走成导航，这一段就没有绕障能力。"
                                     "不盲走！检查 move_base / 地图 / 点位；"
                                     "确实想盲走闭环直行就加 --blind")
                        return False
                    rospy.logwarn("    闭环直行 %.2fm 补上（不绕障）", abs(u))
                    if abs(u) >= 1e-3 and not self.straight.along(
                            u, ax, map_src=self.map_src, line=(a_x, a_y)):
                        return False

            # 3. 量实际走到哪：导航可能停早/停晚、为了绕障碍还偏了一点
            p1 = self.map_src.get(1.0)
            if p1 is None:
                rospy.logwarn("    拿不到 map 位姿，按计划 %.2fm 倒车", abs(u))
                u_act, lat_act = u, 0.0
            else:
                dx, dy = p1[0] - cur[0], p1[1] - cur[1]
                u_act = c * dx + s * dy
                lat_act = -s * dx + c * dy
                rospy.loginfo("    到 B：沿轴 %.2fm（计划 %.2fm，差 %+.2fm），"
                              "横向偏 %+.2fm", u_act, u, u_act - u, lat_act)

            # 走的过程中被障碍/颠簸带出横向偏差的，先挪回通道中线，
            # 否则倒车会带着这个偏差一路走。
            #
            # 导航模式还多一个问题：move_base 的 xy_goal_tolerance=0.25m，
            # 它报 SUCCEEDED 时沿轴可能还差 20 多公分（见 NAV_FIX_TOL 注释）。
            # 所以导航收尾统一交给 _return_to：按 (目标 - 车) 拆成沿轴/侧向，
            # 摆正 -> 横移回线 -> 直行补位，最多两轮。闭环直行那条路不动，
            # 它落点本来就在 5cm 内。
            nav_resid = u - u_act
            if want_nav and (abs(nav_resid) > NAV_FIX_TOL
                             or abs(lat_act) > 0.03):
                if max(abs(nav_resid), abs(lat_act)) <= NAV_FIX_MAX:
                    rospy.loginfo("    导航收尾：沿轴 %+.2fm / 侧向 %+.2fm，补到位",
                                  nav_resid, -lat_act)
                    if not self._return_to(gx, gy, ax, tag='补到 B',
                                           max_off=NAV_FIX_MAX):
                        rospy.logwarn("    补位没成，按现在的落点继续")
                    p2 = self.map_src.get(1.0)
                    if p2 is not None:
                        dx, dy = p2[0] - cur[0], p2[1] - cur[1]
                        u_act = c * dx + s * dy
                        lat_act = -s * dx + c * dy
                        rospy.loginfo("    补完：沿轴 %.2fm（计划 %.2fm，差 %+.2fm），"
                                      "侧向 %+.2fm", u_act, u,
                                      u_act - u, lat_act)
                else:
                    rospy.logwarn("    收尾残差 沿轴 %+.2fm / 侧向 %+.2fm 超过 "
                                  "%.2fm，不自动补 —— 看一眼是不是绕远了或"
                                  "点位标偏了", nav_resid, -lat_act, NAV_FIX_MAX)
            elif abs(lat_act) > 0.03:
                if abs(lat_act) <= 0.35:
                    rospy.loginfo("    横向偏 %.2fm，先挪回中线", lat_act)
                    if not self.shift.run(0.0, -lat_act):
                        return False
                else:
                    rospy.logwarn("    横向偏了 %.2fm，太大没补 —— "
                                  "看一眼是不是绕远了", lat_act)

            # 到 B 时车头可能还差一点，倒车前先转正，免得一路拖回来
            if not self._square_up(ax, '到 B 后'):
                rospy.logwarn("    摆不正（超过 12°），倒车时靠闭环慢慢拉回")

            rt['u_act'] = u_act
            rt['v'] = v
            if not do_back:
                rospy.loginfo("    [单步] ① 完成，实际沿轴 %.2fm。"
                              "下一步点「倒车回 A」", u_act)
                return True
        else:
            u_act = rt.get('u_act', 0.0)

        # 4. ② B->A：按实际距离倒回来
        if do_back:
            # 倒车也按 A→B 那条线量横偏：①走歪了留下的偏差，倒回来要一起收掉，
            # 不然回到 A 就是"偏了 8cm 的 A"，下一段（横移到 C）也跟着偏。
            if abs(u_act) >= 1e-3 and not self.straight.along(
                    -u_act, ax, map_src=self.map_src, line=(a_x, a_y)):
                return False

            # 4.4 倒车落点校一次 A。倒车是"按走了多远倒回来"，长距离下
            #     累积误差能到几厘米，而 ③ 的横移是从这个点起算的 ——
            #     偏 5cm 换道就偏 5cm，下一段起点也跟着偏。这里顺手量一次，
            #     在 4cm 以内就直接过（大多数情况）。
            if self.fix_start and not self._return_to(a_x, a_y, ax, tag='倒车后'):
                rospy.logwarn("    倒车落点离 A 有点远，先按现在的算")

            # 4.5 倒车收尾摆正。倒车为了修横偏会故意带斜头，松手之后车就是斜的，
            #     不摆正直接横移，就是"歪着平移一整段"。
            if not self._square_up(ax, '倒车后'):
                rospy.logerr("    车头偏超过 12°，转不回来。横移会歪着走，"
                             "这段中止 —— 手动摆正后再跑")
                return False
            if not do_shift:
                rospy.loginfo("    [单步] ② 完成，已退回 A。"
                              "下一步点「横移到 C」")
                return True

        # 5. ③ A->C：横移
        if do_shift:
            vv = v if do_fwd else rt.get('v', v)
            if abs(vv) >= 1e-3 and not self.shift.run(0.0, vv,
                                                      target_xy=stop_w):
                return False

            # 5.1 横移用 odom 闭环，而 odom 在侧移方向有 5~6% 的比例误差
            #     （2026-11-23 实测：odom 1.421m / map 1.509m）。走够 odom 的
            #     1.198m 时，map 上还差一截。这里用 map 复测，差得多就补一步。
            self._shift_fix(stop_w, ax, tag='横移后')

            end = self.map_src.get(1.0)
            if end is not None:
                gap = math.hypot(end[0] - stop_w[0], end[1] - stop_w[1])
                # 阈值从 GOTO_TOL(0.30) 收到 0.05：横移是"换道"，差 30cm
                # 才算异常的话，等于把这次 0.32m 的偏差判成正常。
                (rospy.logwarn if gap > 0.05 else rospy.loginfo)(
                    "    落点偏差 %.2fm", gap)
            rt.pop(idx, None)      # 这一段走完，运行时状态不用留
        return True

    def _shift_fix(self, target, ax, tag='', max_step=0.12, tries=2):
        """横移落点用 map 复测后补一小步。

        为什么需要：横移的反馈只有底盘 odom（移动中用 map 会抖），而 odom
        在侧移方向是**按轮子转角折算的**，和真实位移有 5~6% 的比例差。
        2026-11-23 实车：指令 1.198m，odom 报 1.421m，map 实测 1.509m。
        走够 odom 的量停车时，map 上还差 6~8cm。

        这里按轴向把残差拆开：沿轴交给 straight，侧向交给 shift，各限
        max_step、最多 tries 轮。残差 > 0.30m 直接放弃 —— 那不是标定误差，
        是点位标错或定位跳了，再补就是瞎走。

        tries 从 1 提到 2：横移改"主动斜走"之后，落点的纵向残差有一份是
        几何预算（d x tan(3°)=5.2cm/m，一口气走 2.35m 就是 12.2cm），单轮
        12cm 差一点点补不完。分两轮正好盖住，而且第二轮不准就直接返回，
        不多花时间。
        """
        if self.dry or self.map_src is None:
            return True
        for i in range(max(1, tries)):
            p = self.map_src.get(1.0)
            if p is None:
                rospy.logwarn("    %s：拿不到 map 位姿，跳过复测补位", tag)
                return False
            dxw, dyw = target[0] - p[0], target[1] - p[1]
            gap = math.hypot(dxw, dyw)
            if gap <= 0.025:
                rospy.loginfo("    %s：map 复测差 %.1fcm，够准", tag, gap * 100)
                return True
            if gap > 0.30:
                rospy.logwarn("    %s：map 上离目标 %.2fm，太大不补 —— "
                              "点位标错或定位跳了，先看一眼", tag, gap)
                return False

            c, s = math.cos(ax), math.sin(ax)
            du = c * dxw + s * dyw          # 沿轴还差（+ 表示要往前）
            dv = -s * dxw + c * dyw         # 侧向还差（+ 表示要往左）
            rospy.loginfo("    %s：map 复测差 %.1fcm（沿轴 %+.1f / 侧向 %+.1f），补位",
                          tag, gap * 100, du * 100, dv * 100)

            # 侧向用横移。纯沿轴残差不能交给 shift：theta≈180° 时
            # vx 会被 SHIFT_VX_MIN 抬成正数，车会往反方向走。
            if abs(dv) >= 0.03:
                if not self.shift.run(0.0, max(-max_step, min(max_step, dv))):
                    rospy.logwarn("    %s：补位横移没走成", tag)
                    return False
            if abs(du) >= 0.03:
                if not self.straight.along(max(-max_step, min(max_step, du)), ax,
                                           map_src=self.map_src, line=target):
                    rospy.logwarn("    %s：补位直行没走成", tag)
                    return False

        p = self.map_src.get(1.0)
        if p is not None:
            gap = math.hypot(p[0] - target[0], p[1] - target[1])
            (rospy.logwarn if gap > 0.05 else rospy.loginfo)(
                "    %s：补位后落点偏差 %.2fm", tag, gap)
        return True

    def do_rect_shift(self, idx, step):
        """纯横向平移（垂直于道路轴向）。"""
        ax = self._axis_rad(step)
        if ax is None:
            rospy.logerr("没有道路轴向：先跑 python3 mission.py pick-axis --name %s",
                         self.m.name)
            return False

        tx, ty = step['to']
        rospy.loginfo("=" * 58)
        rospy.loginfo("第 %d 段：横移到 (%.2f, %.2f)", idx, tx, ty)

        if self.dry:
            rospy.loginfo("    [dry] 运行时按轴向换算成纯侧移")
            return True

        cur = self.map_src.get(1.0)
        if cur is None:
            rospy.logwarn("    拿不到 map 位姿，跳过")
            return False
        dx, dy = tx - cur[0], ty - cur[1]
        c, s = math.cos(ax), math.sin(ax)
        u = c * dx + s * dy
        v = -s * dx + c * dy
        if abs(u) > 0.15:
            rospy.logwarn("    目标偏离横向线 %.2fm，这一段只做横移，"
                          "纵向差值留给后面的直行", u)
        rospy.loginfo("    横移 %+.2fm（轴向 %.0f°）", v, math.degrees(ax))
        if not self._square_up(ax, '横移前'):
            rospy.logwarn("    车头偏超过 12°，横移会歪着走，自己判断要不要跑")
        ok = self.shift.run(0.0, v, target_xy=(tx, ty))
        # 停稳后按点位复测一次，差得多补一小步（长距离横移靠这个收尾）
        self._shift_fix((tx, ty), ax, tag='横移后')
        return ok

    def run(self, loops=1):
        if not self.m.steps:
            print("任务为空，先用 pick 加几段")
            return 1
        if not self.setup():
            print("tf 没就绪，任务没开始")
            return 1
        total = len(self.m.steps)
        results = []
        for loop in range(loops):
            if loops > 1:
                rospy.loginfo("########## 第 %d/%d 轮 ##########", loop + 1, loops)
            for i, st in enumerate(self.m.steps):
                if rospy.is_shutdown():
                    return 1
                t = st['type']
                if t == 'nav_round':
                    ok = self.do_nav_round(i + 1, st)
                elif t == 'rect_round':
                    ok = self.do_rect_round(i + 1, st)
                elif t == 'shift':
                    ok = self.do_shift(i + 1, st)
                elif t == 'rect_shift':
                    ok = self.do_rect_shift(i + 1, st)
                elif t == 'wait':
                    rospy.sleep(st.get('sec', 1.0))
                    ok = True
                else:
                    rospy.logwarn("未知步骤类型 %s，跳过", t)
                    ok = False
                results.append((i + 1, t, ok))
                rospy.loginfo("第 %d/%d 段 %s", i + 1, total,
                              '完成' if ok else '失败')
                if not ok:
                    rospy.logwarn("这段失败了，继续下一段（想中止就 Ctrl+C）")

        print("")
        print("执行结果")
        print("  %-4s %-10s %s" % ('#', '类型', '结果'))
        for i, t, ok in results:
            print("  %-4d %-10s %s" % (i, t, 'OK' if ok else 'FAIL'))
        bad = sum(1 for _, _, ok in results if not ok)
        print("  共 %d 段，失败 %d 段" % (len(results), bad))
        return 0 if bad == 0 else 2


# ---------------------------------------------------------------- 选点
class Picker(object):
    """订阅 rviz 的 Publish Point，把点击转成任务步骤。

    rviz 操作：工具栏点 "Publish Point"（一个带箭头的小圆点），然后在地图上点。
    每点两下生成一段往返：第一下是起点，第二下是终点。
    """

    def __init__(self, mission, mode='round'):
        self.m = mission
        self.mode = mode
        self.buf = []
        self.count = 0
        self.anchor = None      # sweep 模式：当前通道的锚点 A（本段起点）
        self.fwd = None         # sweep 模式：本段已点的 B（导航到哪）
        self.pts_n = 0          # sweep 模式：已经点了几个点（用来排 A/B/C/D）
        if mode == 'sweep':
            # 中途 Ctrl+C 之后再进来，接着上一段的落点继续，不用重点 A
            self.anchor = mission.last_point()
            if mission.steps:
                self.pts_n = 2 * len(mission.steps) + 1   # 下一段从 D/E/F 接着排
        self.sub = rospy.Subscriber('/clicked_point', PointStamped,
                                    self._cb, queue_size=5)
        self.mpub = rospy.Publisher('/mission_points', MarkerArray,
                                    queue_size=1, latch=True)
        # 退出时把 rviz 里画过的点擦掉，否则 latch 住会一直留在地图上，
        # 下次看到分不清是这次点的还是上次剩的。
        rospy.on_shutdown(self._clear_markers)
        rospy.sleep(0.5)
        self._redraw()

    def _clear_markers(self):
        """给 rviz 发一条 DELETEALL，把 /mission_points 上的点全清掉。"""
        if MarkerArray is None or self.mpub is None:
            return
        try:
            arr = MarkerArray()
            kill = Marker()
            kill.action = Marker.DELETEALL
            arr.markers.append(kill)
            self.mpub.publish(arr)
            rospy.sleep(0.2)
        except Exception:
            pass

    def _redraw(self):
        """把已选的点画到 rviz（订阅 /mission_points 就能看到）。"""
        if MarkerArray is None:
            return
        arr = MarkerArray()
        kill = Marker()
        kill.action = Marker.DELETEALL
        arr.markers.append(kill)
        mid = 1
        for i, s in enumerate(self.m.steps):
            if s['type'] in ('nav_round', 'rect_round'):
                a, b = s['start'], s['end']
                # 正交段画成直角：沿轴一段 + 垂直一段，一眼能看出不会斜着走
                pts = [a[:2], b[:2]]
                nodes = [(a, (0.09, 0.37, 0.65)), (b, (0.73, 0.46, 0.09))]
                if s['type'] == 'rect_round':
                    ax = self._axis_rad()
                    u = self._along(b[0], b[1], a[0], a[1])
                    if ax is not None and u is not None and abs(u) > 0.01:
                        corner = [a[0] + math.cos(ax) * u,
                                  a[1] + math.sin(ax) * u]
                        sp = self.m.rect_stop(s)
                        # A -> B 再回 A（往返重合），然后 A -> C 横移
                        pts = [a[:2], corner, a[:2], sp[:2]]
                        nodes = [(a, (0.09, 0.37, 0.65)),
                                 (corner, (0.73, 0.46, 0.09)),
                                 (sp, (0.16, 0.62, 0.36))]
                line = Marker()
                line.header.frame_id = 'map'
                line.ns = 'seg'
                line.id = mid
                mid += 1
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.scale.x = 0.04
                if s['type'] == 'rect_round':
                    line.color.r, line.color.g, line.color.b, line.color.a = 0.10, 0.60, 0.35, 0.9
                else:
                    line.color.r, line.color.g, line.color.b, line.color.a = 0.09, 0.37, 0.65, 0.85
                line.points = []
                for q in pts:
                    mkp = Point()
                    mkp.x, mkp.y, mkp.z = q[0], q[1], 0.05
                    line.points.append(mkp)
                arr.markers.append(line)
                for pt, col in nodes:
                    mk = Marker()
                    mk.header.frame_id = 'map'
                    mk.ns = 'pt'
                    mk.id = mid
                    mid += 1
                    mk.type = Marker.SPHERE
                    mk.action = Marker.ADD
                    mk.scale.x = mk.scale.y = mk.scale.z = 0.16
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = col[0], col[1], col[2], 0.95
                    mk.pose.position.x = pt[0]
                    mk.pose.position.y = pt[1]
                    mk.pose.position.z = 0.08
                    arr.markers.append(mk)
            elif s['type'] in ('shift', 'rect_shift'):
                t = s['to']
                mk = Marker()
                mk.header.frame_id = 'map'
                mk.ns = 'shift'
                mk.id = mid
                mid += 1
                mk.type = Marker.CUBE
                mk.action = Marker.ADD
                mk.scale.x = mk.scale.y = 0.14
                mk.scale.z = 0.10
                if s['type'] == 'rect_shift':
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.55, 0.25, 0.65, 0.95
                else:
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.53, 0.34, 0.07, 0.95
                mk.pose.position.x = t[0]
                mk.pose.position.y = t[1]
                mk.pose.position.z = 0.08
                arr.markers.append(mk)
        self.mpub.publish(arr)

    def _add_rect(self, ax, ay, bx, by, cx, cy):
        """A -> B 直行 -> 倒回 A -> 从 A 横移到 C，存成一段 rect_round。"""
        u = self._along(bx, by, ax, ay)
        v = self._perp(cx, cy, ax, ay)
        step = {
            'type': 'rect_round',
            'start': [round(ax, 3), round(ay, 3)],
            'end': [round(bx, 3), round(by, 3)],
            'to': [round(cx, 3), round(cy, 3)],
        }
        if u is not None and v is not None:
            r = math.radians(self.m.data['axis']['deg'])
            step['stop'] = [round(ax - math.sin(r) * v, 3),
                            round(ay + math.cos(r) * v, 3)]
        self.m.append(step)

        print("  [+] 往返换道：A(%.2f, %.2f) -> B(%.2f, %.2f) -> C(%.2f, %.2f)"
              % (ax, ay, bx, by, cx, cy))
        if u is None:
            print("       还没定义轴向，先跑 pick-axis 才能算直行/横移分量")
        else:
            w1 = '导航' if u >= 0.05 else ('直行' if u >= 0 else '后退')
            w2 = '后退' if u >= 0 else '直行'
            print("       %s %.2fm -> %s %.2fm（回 A）-> 横移 %+.2fm"
                  % (w1, abs(u), w2, abs(u), v))
            if step.get('stop'):
                print("       落点 (%.2f, %.2f)，下一段从这里接着走"
                      % (step['stop'][0], step['stop'][1]))
        self._redraw()
        return step

    def _cb(self, msg):
        p = msg.point
        self.count += 1

        # ---- 定轴向：两点连线 ----
        if self.mode == 'axis':
            self.buf.append((p.x, p.y))
            if len(self.buf) == 1:
                print("  [1/2] 轴向参考点 A (%.2f, %.2f)" % (p.x, p.y))
                print("        再点同一通道上更远的另一点，方向取 A -> B")
                return
            (ax, ay), (bx, by) = self.buf[0], self.buf[1]
            self.buf = []
            yaw = math.atan2(by - ay, bx - ax)
            self.m.data['axis'] = {
                'deg': round(math.degrees(yaw), 2),
                'a': [round(ax, 3), round(ay, 3)],
                'b': [round(bx, 3), round(by, 3)],
            }
            self.m.save()
            print("  [轴] 道路正方向 %.2f°（取 A->B 方向）" % math.degrees(yaw))
            print("       直行 = 这个方向，后退 = 反方向，横移 = 垂直方向")
            return

        # ---- 单点：平移 / 横移 ----
        if self.mode == 'shift':
            self.m.append({'type': 'shift',
                           'to': [round(p.x, 3), round(p.y, 3)]})
            print("  [+] 平移段 -> (%.2f, %.2f)" % (p.x, p.y))
            self._redraw()
            return
        if self.mode == 'rect-shift':
            self.m.append({'type': 'rect_shift',
                           'to': [round(p.x, 3), round(p.y, 3)]})
            prev = self.m.last_point()
            v = None if prev is None else self._perp(p.x, p.y, prev[0], prev[1])
            u = None if prev is None else self._along(p.x, p.y, prev[0], prev[1])
            print("  [+] 横移段 -> (%.2f, %.2f)" % (p.x, p.y))
            if v is None:
                print("       还没定义轴向，先跑 pick-axis")
            else:
                print("       横向 %+.2fm%s" %
                      (v, '' if abs(u) < 0.10
                       else '，另有纵向 %+.2fm（横移不会走过去）' % u))
            self._redraw()
            return

        # ---- 扫道：想点多少点多少，一段接一段往旁边挪 ----
        # A ->B 导航 -> 倒回 A -> 横移到 C；下一段的起点自动取本段落点，
        # 所以只点 A、B、C、D、E、F ...，每两点多出一段，没有段数上限。
        if self.mode == 'sweep':
            n = len(self.m.steps) + 1
            i = self.pts_n
            self.pts_n += 1
            L = self._letter(i)
            if self.anchor is None:
                self.anchor = (p.x, p.y)
                print("  [段 %d] %s 起点 (%.2f, %.2f)　← 整轮只点这一次"
                      % (n, L, p.x, p.y))
                print("         接着点 %s：这一段导航到哪（同一条通道上）"
                      % self._letter(i + 1))
                self._redraw()
                return
            if self.fwd is None:
                self.fwd = (p.x, p.y)
                u = self._along(p.x, p.y, self.anchor[0], self.anchor[1])
                tail = '' if u is None else '，沿轴 %+.2fm' % u
                print("  [段 %d] %s 折返点 (%.2f, %.2f)%s"
                      % (n, L, p.x, p.y, tail))
                print("         再点 %s：从落点横移到哪（下一条通道）"
                      % self._letter(i + 1))
                return

            ax, ay = self.anchor
            bx, by = self.fwd
            self._add_rect(ax, ay, bx, by, p.x, p.y)

            u = self._along(bx, by, ax, ay)
            v = self._perp(p.x, p.y, ax, ay)
            if u is not None and abs(v) < 0.05:
                print("       注意：横移只有 %+.2fm，等于原地往返，车道其实没换"
                      % v)
            if u is not None and u < 0.05:
                print("       注意：B 在车后面（沿轴 %+.2fm），这段会先倒着走"
                      % u)

            step = self.m.steps[-1]
            sp = self.m.rect_stop(step)
            self.anchor = (sp[0], sp[1])
            self.fwd = None
            print("         车停 (%.2f, %.2f)，已录 %d 段"
                  % (sp[0], sp[1], len(self.m.steps)))
            print("         接着点 %s：从 (%.2f, %.2f) 导航到哪 —— "
                  "点下去就继续，Ctrl+C 收工"
                  % (self._letter(i + 1), sp[0], sp[1]))
            self._redraw()
            return

        # ---- 正交往返换道：三点 A / B / C ----
        if self.mode == 'rect':
            self.buf.append((p.x, p.y))
            n = len(self.buf)
            if n == 1:
                print("  [1/3] A 起点 (%.2f, %.2f)" % (p.x, p.y))
                print("        再点 B：直行到哪、从哪倒回来")
                return
            if n == 2:
                print("  [2/3] B 折返点 (%.2f, %.2f)" % (p.x, p.y))
                print("        再点 C：从 A 横移到哪")
                return
            (ax, ay), (bx, by), (cx, cy) = self.buf
            self.buf = []
            self._add_rect(ax, ay, bx, by, cx, cy)
            return

        # ---- 两点：往返回路 ----
        self.buf.append((p.x, p.y))
        if len(self.buf) == 1:
            print("  [1/2] 起点 (%.2f, %.2f)，再点一下终点" % (p.x, p.y))
            return
        (ax, ay), (bx, by) = self.buf[0], self.buf[1]
        self.buf = []
        yaw = math.atan2(by - ay, bx - ax)
        idx = len(self.m.steps)

        step = {
            'type': 'nav_round',
            'traj': self.m.traj_name(idx),
            'start': [round(ax, 3), round(ay, 3), round(yaw, 5)],
            'end': [round(bx, 3), round(by, 3), round(yaw, 5)],
        }
        self.m.append(step)
        print("  [+] 往返段 %s：(%.2f, %.2f) -> (%.2f, %.2f)，%.2fm，朝向 %.0f°"
              % (step['traj'], ax, ay, bx, by,
                 math.hypot(bx - ax, by - ay), math.degrees(yaw)))
        self._redraw()

    # ---- 轴向分解小工具 ----
    @staticmethod
    def _letter(n):
        """第 n 个点叫什么：A B C ... Z，超过 26 个用 P1 P2 接着排。"""
        return chr(ord('A') + n) if n < 26 else 'P%d' % (n - 25)

    def _axis_rad(self):
        ax = self.m.data.get('axis')
        return None if not ax else math.radians(ax['deg'])

    def _along(self, x, y, x0=None, y0=None):
        ax = self._axis_rad()
        if ax is None:
            return None
        if x0 is None:
            x0, y0 = 0.0, 0.0
        return (math.cos(ax) * (x - x0) + math.sin(ax) * (y - y0))

    def _perp(self, x, y, x0=None, y0=None):
        ax = self._axis_rad()
        if ax is None:
            return None
        if x0 is None:
            x0, y0 = 0.0, 0.0
        return (-math.sin(ax) * (x - x0) + math.cos(ax) * (y - y0))

    def spin(self):
        print("")
        print("在 rviz 里用 Publish Point 工具点地图。Ctrl+C 结束。")
        if self.mode == 'axis':
            print("点两下定义道路正方向：A 点、B 点，方向取 A -> B。")
        elif self.mode == 'round':
            print("每两个点生成一段「导航去 + 倒车回」。")
        elif self.mode == 'rect':
            print("每三个点生成一段「往返换道」：A 起点、B 折返点、C 横移目标。")
            print("  走法：A 直行到 B -> 倒车回 A -> 从 A 横移到 C，车头始终不动。")
        elif self.mode == 'sweep':
            print("扫道：只点 A 一次，之后一直点下去，每两点出一段，段数不限。")
            print("  点的顺序：A、B、C、D、E、F ...")
            print("  第 1 段 A->B 导航 -> 倒回 A -> 横移到 C；")
            print("  第 2 段 C->D 导航 -> 倒回 C -> 横移到 E；")
            print("  第 3 段 E->F 导航 -> ... 起点自动取上一段的落点，不用再点 A。")
            if self.anchor is not None:
                print("  （任务里已有 %d 段，从落点 (%.2f, %.2f) 接着录）"
                      % (len(self.m.steps), self.anchor[0], self.anchor[1]))
        elif self.mode == 'rect-shift':
            print("每点一下生成一段「纯横移」（垂直于道路轴向）。")
        else:
            print("每点一下生成一段「平移过去」的直线。")
        print("")
        try:
            while not rospy.is_shutdown() and not STOP.is_set():
                rospy.sleep(0.2)
        except KeyboardInterrupt:
            print("")
        self._clear_markers()
        print("已保存 %d 段 -> %s" % (len(self.m.steps), self.m.path))


# ---------------------------------------------------------------- 入口
def _ros_up(timeout=0.3):
    """roscore 在不在。只做一次 TCP 探测，不去碰 rospy.init_node ——
    没有 master 时 init_node 要重试很久，`clear` 就卡在这儿了。"""
    uri = os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')
    try:
        host = uri.split('//', 1)[1].split(':')[0]
        port = int(uri.rstrip('/').rsplit(':', 1)[1])
    except Exception:
        host, port = 'localhost', 11311
    try:
        s = socket.create_connection((host, port), timeout)
        s.close()
        return True
    except Exception:
        return False


def wipe_markers():
    """清掉 rviz 里残留的点位。

    /mission_points 是 latch 话题：发图的进程退出后，最后一条消息仍留在
    话题上，rviz 就一直画着。所以清完 json 还得再发一条 DELETEALL 盖掉它。
    """
    if rospy is None or MarkerArray is None or not _ros_up():
        return False
    try:
        rospy.init_node('mission_clear', anonymous=True, disable_signals=True)
        pub = rospy.Publisher('/mission_points', MarkerArray,
                              queue_size=1, latch=True)
        rospy.sleep(0.4)          # 等订阅端连上，早发出去没人收
        arr = MarkerArray()
        kill = Marker()
        kill.action = Marker.DELETEALL
        arr.markers.append(kill)
        for _ in range(2):
            pub.publish(arr)
            rospy.sleep(0.2)
        return True
    except Exception as e:
        print("（rviz 点位没清掉：%s）" % e)
        return False


def main():
    global STRAIGHT_LAT_K, STRAIGHT_YAW_K, STRAIGHT_W_MAX, STRAIGHT_HEAD_MAX
    ap = argparse.ArgumentParser(
        description="多段往返 + 平移的任务编排器（含 rviz 选点）")
    ap.add_argument('action',
                    choices=['pick', 'pick-shift', 'pick-rect', 'pick-rect-shift',
                             'pick-sweep', 'pick-axis', 'show', 'run',
                             'clear', 'undo'],
                    help="pick=点两点生成往返; pick-shift=点一点生成平移; "
                         "pick-axis=点两点定义道路轴向; "
                         "pick-rect=点三点生成往返换道(A->B->回A->横移到C); "
                         "pick-sweep=点一次 A 之后无限点下去，自动串成多段扫道; "
                         "pick-rect-shift=点一点生成纯横移; "
                         "show=看序列; run=执行; undo=删最后一段; clear=清空")
    ap.add_argument('--axis-deg', type=float, default=None,
                    help="直接给道路轴向（度），不点图。例：--axis-deg 0")
    ap.add_argument('--name', required=True, help="任务名，文件是 mission_<name>.json")
    ap.add_argument('--loop', type=int, default=1, help="整个任务重复几轮")
    ap.add_argument('--speed', type=float, default=0.18, help="倒车速度 m/s")
    ap.add_argument('--dry-run', action='store_true', help="只打印计划不动车")
    ap.add_argument('--no-delay', action='store_true', help="跳过倒计时")
    ap.add_argument('--goto-start', action='store_true',
                    help="往返段先去设定起点再开录（默认不去，就地开录）")
    ap.add_argument('--nav', action='store_true',
                    help="A->B 用 move_base 导航（能绕障）。默认不用，走闭环直行")
    ap.add_argument('--no-nav', dest='nav', action='store_false',
                    help="显式选闭环直行（默认就是，留着是为了老命令不报错）")
    ap.add_argument('--blind', action='store_true',
                    help="--nav 且导航失败时允许闭环盲走补上（默认不允许："
                         "没有绕障能力就停下）")
    ap.add_argument('--no-fix-start', dest='fix_start', action='store_false',
                    help="起步不回 A（默认会先把自己搬到 A 点再走）")
    ap.add_argument('--lat-k', type=float, default=None,
                    help="直行横向增益，默认 %.2f。还摇就往下调" % STRAIGHT_LAT_K)
    ap.add_argument('--yaw-k', type=float, default=None,
                    help="直行朝向增益，默认 %.2f。要更硬就往上调" % STRAIGHT_YAW_K)
    ap.add_argument('--w-max', type=float, default=None,
                    help="直行角速度上限 rad/s，默认 %.2f" % STRAIGHT_W_MAX)
    ap.add_argument('--head-max', type=float, default=None,
                    help="纠偏时车头最大转角（度），默认 %.0f"
                         % math.degrees(STRAIGHT_HEAD_MAX))
    a = ap.parse_args()

    # 现场调参：命令行能盖掉模块默认值，不用改文件
    tuned = False
    if a.lat_k is not None:
        STRAIGHT_LAT_K = a.lat_k
        tuned = True
    if a.yaw_k is not None:
        STRAIGHT_YAW_K = a.yaw_k
        tuned = True
    if a.w_max is not None:
        STRAIGHT_W_MAX = a.w_max
        tuned = True
    if a.head_max is not None:
        STRAIGHT_HEAD_MAX = math.radians(a.head_max)
        tuned = True
    if tuned:
        print("直行增益：K_LAT=%.2f  K_YAW=%.2f  W_MAX=%.2f rad/s  头角上限=%.1f°"
              "（阻尼比 ζ=%.2f）"
              % (STRAIGHT_LAT_K, STRAIGHT_YAW_K, STRAIGHT_W_MAX,
                 math.degrees(STRAIGHT_HEAD_MAX),
                 math.sqrt(STRAIGHT_YAW_K) / (2 * math.sqrt(STRAIGHT_LAT_K))))

    m = Mission(a.name)

    if a.action == 'show':
        m.show()
        return 0
    if a.action == 'clear':
        m.clear()
        print("已清空 %s" % m.path)
        if wipe_markers():
            print("已清掉 rviz 里的点位显示")
        return 0
    if a.action == 'undo':
        if not m.steps:
            print("任务本来就是空的")
            return 0
        gone = m.steps.pop()
        m.save()
        print("已删除最后一段: %s" % gone.get('type'))
        m.show()
        return 0

    if rospy is None:
        print("没有 rospy —— 先 source ROS 环境再跑这个脚本")
        return 1
    rospy.init_node('mission_%s' % a.action.replace('-', '_'), anonymous=True)

    if a.action == 'pick-axis':
        if a.axis_deg is None:
            p = Picker(m, 'axis')
            p.spin()
        else:
            m.data['axis'] = {'deg': round(a.axis_deg, 2), 'a': [0.0, 0.0],
                              'b': [0.0, 0.0], 'manual': True}
            m.save()
            print("道路轴向已设为 %.2f°（手动输入）" % a.axis_deg)
            print("直行/后退 = 这个方向，横移 = 垂直方向")
        return 0

    if a.action in ('pick', 'pick-shift', 'pick-rect', 'pick-rect-shift',
                   'pick-sweep'):
        mode = {'pick': 'round', 'pick-shift': 'shift',
                'pick-rect': 'rect', 'pick-rect-shift': 'rect-shift',
                'pick-sweep': 'sweep'}[a.action]
        p = Picker(m, mode)
        p.spin()
        return 0

    if a.action == 'run':
        m.show()
        if not a.no_delay and not a.dry_run:
            print("")
            print("  确认通道内无人无障碍，%d 秒后开始" % 5)
            for i in (5, 4, 3, 2, 1):
                print("  %d..." % i)
                rospy.sleep(1.0)
        r = Runner(m, dry_run=a.dry_run, speed=a.speed, no_delay=a.no_delay,
                   goto_start=a.goto_start, use_nav=a.nav,
                   blind=a.blind, fix_start=a.fix_start)
        return r.run(loops=a.loop)

    return 0


if __name__ == '__main__':
    sys.exit(main())
