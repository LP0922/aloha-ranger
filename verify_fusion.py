#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
verify_fusion.py -- 离线验证 底盘轮速里程计 + 激光里程计 融合（不需要 ROS）

【两路 odom 的毛病正好互补】
  rf2o       看真实环境，长期不漂；但相邻帧点云重叠少时选点跳变，
             单帧能跳 10~30cm，旋转时最差。
  底盘 odom  编码器+舵角积分，平滑、50Hz、永不突跳；但打滑就废，且长期累积。

【核心：怎么区分"跳变"和"真漂移"】
  两者表现出来的残差都大，但形状完全不同：
      跳变   残差一帧内突然从 0 蹦到 20cm，一两帧后又回来   -> 残差突变
      漂移   残差慢慢长起来，而且一直在那儿                  -> 残差缓变

  所以判据放在"残差的帧间变化量"上，而不是残差本身的大小：
      |e_k - e_{k-1}| > 门限  ->  这一帧是跳变，丢掉不修
      否则                    ->  正常按增益修

  第一版试过"残差持续大就放大增益"，方向是错的：打滑造成的残差是
  持续的大值，会先把增益顶到 0.85，之后来的跳变就全盘吃进去了。
  仿真里那一版最大误差 56cm，比固定增益的 26cm 还差 —— 记在这里，
  别再绕回去。

【模型】
  真值轨迹：直行 -> 左转 90° -> 直行，速度 0.18 m/s（和实车一致）
  rf2o     ：真值 + 高斯噪声 + 偶发跳变（持续 1~3 帧）
  底盘     ：真值 + 线速度打滑 15% + 角速度打滑 3% + 小噪声 + 累积

跑法: python3 verify_fusion.py
"""

import math
import random

DT = 0.02                 # 50Hz 仿真步长
RF2O_EVERY = 5            # 每 5 步出一帧 rf2o = 10Hz

# ---- 融合参数（对应 odom_fusion.py 的命令行默认值）----
K_POS = 0.30
K_YAW = 0.50
JUMP_GATE = 0.05          # 残差帧间变化超过这个就算跳变，丢弃 m
MAX_SKIP = 10             # 连续丢这么多帧还没回来，就当是真的变了，强制接受
CORR_MAX = 0.20           # 单帧最大修正量（向量限幅）m
CORR_MAX_YAW = 8.0        # 单帧最大航向修正 度

# ---- 噪声模型 ----
RF2O_NOISE_XY = 0.004     # 4mm
RF2O_NOISE_YAW = math.radians(0.3)
SLIP_LIN = 1.15           # 线速度打滑：轮子多转 15%
SLIP_ANG = 1.03           # 角速度打滑（四轮四转，转向打滑小得多）
VS_NOISE = 0.02
JUMP_PROB = 0.020         # 每帧 rf2o 跳变概率
JUMP_MAG = 0.20           # 跳变幅度 m

# 静止时 rf2o 的系统性漂移（实车实测 30s 漂 15cm / 7°）。
# 注意这不是零均值噪声 —— 它会一路累积，正是"手动纠正完又慢慢跑掉"的来源。
STILL_DRIFT = 0.005       # m/s
STILL_DRIFT_YAW = math.radians(0.24)   # rad/s


def wrap_pi(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


def make_truth(T=40.0, still=0.0):
    """真值轨迹：先静止 still 秒，再 直行 12s -> 左转 90° -> 直行。

    still>0 用来验证 ZUPT：车明明没动，rf2o 却会漂，看融合跟不跟。
    """
    out = []
    x = y = yaw = 0.0
    t = 0.0
    while t < T:
        if t < still:
            v, w = 0.0, 0.0
        elif t < still + 12.0:
            v, w = 0.18, 0.0
        elif t < still + 20.7:               # 半径 1m，90°
            v, w = 0.18, 0.18
        else:
            v, w = 0.18, 0.0
        out.append((x, y, yaw))
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap_pi(yaw + w * DT)
        t += DT
    return out


def clamp_vec(ex, ey, lim):
    """向量限幅：按合成长度等比缩，不是按分量各自截。

    分量各自截的话，斜着跳 45° 能放过 √2 倍的量，实车看到的就是
    "限幅 20cm 却蹦了 28cm"。
    """
    n = math.hypot(ex, ey)
    if n <= lim or n < 1e-9:
        return ex, ey
    s = lim / n
    return ex * s, ey * s


def run(truth, k_pos=K_POS, k_yaw=K_YAW, gate=JUMP_GATE,
        corr_max=CORR_MAX, slip_lin=SLIP_LIN, slip_ang=SLIP_ANG,
        use_gate=True, use_zupt=True, zupt_time=0.5):
    """跑一遍，返回三种策略的误差序列。"""
    rng = random.Random(12345)

    p_rf = [0.0, 0.0, 0.0]        # 纯 rf2o（直接拿观测）
    p_bs = [0.0, 0.0, 0.0]        # 纯底盘（增量积分）
    p_fu = [0.0, 0.0, 0.0]        # 融合

    e_prev = [0.0, 0.0]           # 上一帧的位置残差
    rf_bias = [0.0, 0.0, 0.0]     # rf2o 静止时的系统性漂移
    rf_obs = None
    rf_new = False
    skip = 0
    still = 0.0                   # 底盘连续静止多久
    jump_left = 0
    jump_dir = [0.0, 0.0, 0.0]
    n_jump = 0
    n_skip = 0
    n_zupt = 0

    errs = {'rf': [], 'bs': [], 'fu': []}
    jerk_fu = jerk_rf = 0.0
    last_fu = last_rf = None

    for i, (tx, ty, tyaw) in enumerate(truth):
        # 真值这一步的速度（由相邻点差分，误差可忽略）
        if i + 1 < len(truth):
            nx, ny, nyaw = truth[i + 1]
            dx, dy = nx - tx, ny - ty
            v = math.hypot(dx, dy) / DT
            w = wrap_pi(nyaw - tyaw) / DT
        else:
            v, w = 0.0, 0.0

        # rf2o 静止时的系统性漂移：每个仿真步都累积，与出帧频率无关
        if v < 1e-3:
            rf_bias[0] += STILL_DRIFT * DT
            rf_bias[1] += STILL_DRIFT * 0.35 * DT
            rf_bias[2] += STILL_DRIFT_YAW * DT

        # ---------- 底盘：打滑 + 噪声 ----------
        vb = v * slip_lin * (1.0 + rng.gauss(0, VS_NOISE))
        wb = w * slip_ang * (1.0 + rng.gauss(0, VS_NOISE))
        c, s = math.cos(p_bs[2]), math.sin(p_bs[2])
        dxb, dyb = c * vb * DT, s * vb * DT
        p_bs = [p_bs[0] + dxb, p_bs[1] + dyb, wrap_pi(p_bs[2] + wb * DT)]

        # ---------- rf2o：真值 + 噪声 + 偶发跳变 ----------
        if i % RF2O_EVERY == 0:
            if jump_left == 0 and rng.random() < JUMP_PROB:
                jump_left = rng.randint(1, 3)
                jump_dir = [rng.gauss(0, JUMP_MAG), rng.gauss(0, JUMP_MAG),
                            rng.gauss(0, math.radians(2.0))]
                n_jump += 1
            ox = tx + rf_bias[0] + rng.gauss(0, RF2O_NOISE_XY)
            oy = ty + rf_bias[1] + rng.gauss(0, RF2O_NOISE_XY)
            oyaw = tyaw + rf_bias[2] + rng.gauss(0, RF2O_NOISE_YAW)
            if jump_left > 0:
                ox += jump_dir[0]
                oy += jump_dir[1]
                oyaw += jump_dir[2]
                jump_left -= 1
            rf_obs = [ox, oy, oyaw]
            rf_new = True
            p_rf = list(rf_obs)

        # ---------- 零速检测（ZUPT）----------
        # 底盘这一步的增量几乎为 0 -> 车真的没动。
        # 实测底盘静止 30s 漂 0.0cm，同一时间 rf2o 漂 15cm/7°，
        # 所以这时候 rf2o 说什么都不听。
        if math.hypot(dxb, dyb) + abs(wb * DT) < 1e-4:
            still += DT
        else:
            still = 0.0

        # ---------- 融合：预测 ----------
        c, s = math.cos(p_fu[2]), math.sin(p_fu[2])
        p_fu = [p_fu[0] + c * vb * DT, p_fu[1] + s * vb * DT,
                wrap_pi(p_fu[2] + wb * DT)]

        # ---------- 融合：修正 ----------
        if rf_new and rf_obs is not None:
            rf_new = False

            if use_zupt and still >= zupt_time:
                n_zupt += 1
                errs['rf'].append(math.hypot(p_rf[0] - tx, p_rf[1] - ty))
                errs['bs'].append(math.hypot(p_bs[0] - tx, p_bs[1] - ty))
                errs['fu'].append(math.hypot(p_fu[0] - tx, p_fu[1] - ty))
                if last_fu is not None:
                    jerk_fu = max(jerk_fu, math.hypot(
                        p_fu[0] - last_fu[0], p_fu[1] - last_fu[1]))
                if last_rf is not None:
                    jerk_rf = max(jerk_rf, math.hypot(
                        p_rf[0] - last_rf[0], p_rf[1] - last_rf[1]))
                last_fu, last_rf = list(p_fu), list(p_rf)
                continue

            ex = rf_obs[0] - p_fu[0]
            ey = rf_obs[1] - p_fu[1]
            eyaw = wrap_pi(rf_obs[2] - p_fu[2])

            de = math.hypot(ex - e_prev[0], ey - e_prev[1])
            if use_gate and de > gate:
                skip += 1
                n_skip += 1
                if skip < MAX_SKIP:
                    # 残差突变 -> 判定跳变，这一帧不修，继续用底盘预测顶着
                    e_prev = [ex, ey]
                    errs['rf'].append(math.hypot(p_rf[0] - tx, p_rf[1] - ty))
                    errs['bs'].append(math.hypot(p_bs[0] - tx, p_bs[1] - ty))
                    errs['fu'].append(math.hypot(p_fu[0] - tx, p_fu[1] - ty))
                    if last_fu is not None:
                        jerk_fu = max(jerk_fu, math.hypot(
                            p_fu[0] - last_fu[0], p_fu[1] - last_fu[1]))
                    if last_rf is not None:
                        jerk_rf = max(jerk_rf, math.hypot(
                            p_rf[0] - last_rf[0], p_rf[1] - last_rf[1]))
                    last_fu, last_rf = list(p_fu), list(p_rf)
                    continue
            else:
                skip = 0

            e_prev = [ex, ey]
            ex, ey = clamp_vec(ex, ey, corr_max)
            yl = math.radians(CORR_MAX_YAW)
            eyaw = max(-yl, min(yl, eyaw))
            p_fu = [p_fu[0] + k_pos * ex, p_fu[1] + k_pos * ey,
                    wrap_pi(p_fu[2] + k_yaw * eyaw)]

        # ---------- 记录 ----------
        errs['rf'].append(math.hypot(p_rf[0] - tx, p_rf[1] - ty))
        errs['bs'].append(math.hypot(p_bs[0] - tx, p_bs[1] - ty))
        errs['fu'].append(math.hypot(p_fu[0] - tx, p_fu[1] - ty))

        if last_fu is not None:
            jerk_fu = max(jerk_fu, math.hypot(p_fu[0] - last_fu[0],
                                              p_fu[1] - last_fu[1]))
        if last_rf is not None:
            jerk_rf = max(jerk_rf, math.hypot(p_rf[0] - last_rf[0],
                                              p_rf[1] - last_rf[1]))
        last_fu, last_rf = list(p_fu), list(p_rf)

    def stat(a):
        n = len(a)
        return (sum(a) / n, max(a), math.sqrt(sum(v * v for v in a) / n))

    return {
        'rf': stat(errs['rf']), 'bs': stat(errs['bs']), 'fu': stat(errs['fu']),
        'jerk_fu': jerk_fu, 'jerk_rf': jerk_rf,
        'n_jump': n_jump, 'n_skip': n_skip, 'n_zupt': n_zupt,
        'errs': errs,
    }


def main():
    truth = make_truth(40.0)
    print("真值: 直行 12s -> 左转 90°(半径 1m) -> 直行，共 %.1fm" % (0.18 * 40.0))
    print("rf2o: %.0fmm 噪声 + %.0f%% 概率跳变 %.0fcm（持续 1~3 帧）" %
          (RF2O_NOISE_XY * 1000, JUMP_PROB * 100, JUMP_MAG * 100))
    print("底盘: 线速度打滑 %.0f%%、角速度打滑 %.0f%%" %
          ((SLIP_LIN - 1) * 100, (SLIP_ANG - 1) * 100))
    print()

    print("=== 1. 三种策略 ===")
    print("%-10s %10s %10s %10s" % ("策略", "平均", "最大", "RMSE"))
    print("-" * 44)
    r = run(truth)
    for key, label in (('rf', '纯 rf2o'), ('bs', '纯底盘'), ('fu', '融合')):
        avg, mx, rms = r[key]
        print("%-10s %9.1fcm %9.1fcm %9.1fcm" %
              (label, avg * 100, mx * 100, rms * 100))
    print()
    print("单帧最大突跳（move_base 最怕输出突然蹦一下）:")
    print("  纯 rf2o %.1fcm  ->  融合 %.1fcm" %
          (r['jerk_rf'] * 100, r['jerk_fu'] * 100))
    print("  rf2o 跳了 %d 次，融合丢了 %d 帧（判定为跳变不修）" %
          (r['n_jump'], r['n_skip']))
    print()

    print("=== 2. 位置增益 k_pos ===")
    print("%8s %10s %10s %10s" % ("k_pos", "平均", "最大", "单帧突跳"))
    print("-" * 42)
    for k in (0.05, 0.10, 0.20, 0.30, 0.50, 0.70):
        rr = run(truth, k_pos=k)
        avg, mx, _ = rr['fu']
        print("%8.2f %9.1fcm %9.1fcm %9.1fcm" %
              (k, avg * 100, mx * 100, rr['jerk_fu'] * 100))
    print()
    print("太小 -> 追不上 rf2o 的真漂移，底盘打滑累积跑掉")
    print("太大 -> 每帧把 rf2o 噪声也搬进输出")

    print()
    print("=== 3. 跳变门开/关（本方案的核心）===")
    print("%-12s %10s %10s %10s" % ("方式", "平均", "最大", "单帧突跳"))
    print("-" * 46)
    for ug, label in ((False, '关（直接修）'), (True, '开（跳变门）')):
        rr = run(truth, use_gate=ug)
        avg, mx, _ = rr['fu']
        print("%-12s %9.1fcm %9.1fcm %9.1fcm" %
              (label, avg * 100, mx * 100, rr['jerk_fu'] * 100))
    print()
    print("关掉的时候 rf2o 一跳，融合位姿立刻跟着跳 -> move_base 会以为车瞬移")

    print()
    print("=== 4. 跳变门限敏感性 ===")
    print("%10s %10s %10s %8s" % ("门限", "最大误差", "单帧突跳", "丢帧数"))
    print("-" * 44)
    for g in (0.02, 0.03, 0.05, 0.08, 0.12):
        rr = run(truth, gate=g)
        avg, mx, _ = rr['fu']
        print("%9.0fcm %9.1fcm %9.1fcm %8d" %
              (g * 100, mx * 100, rr['jerk_fu'] * 100, rr['n_skip']))
    print()
    print("太小 -> 正常噪声也被当跳变，融合基本不听 rf2o，退回纯底盘（打滑会跑）")
    print("太大 -> 跳变漏过去，突跳变大")

    print()
    print("=== 5. 打滑程度鲁棒性 ===")
    print("%-22s %10s %10s" % ("场景", "平均", "最大"))
    print("-" * 46)
    for label, kw in (('轻微打滑 5%', dict(slip_lin=1.05, slip_ang=1.01)),
                      ('实际 15%/3%', dict()),
                      ('严重打滑 50%', dict(slip_lin=1.50, slip_ang=1.05)),
                      ('几乎不打滑 0%', dict(slip_lin=1.00, slip_ang=1.00))):
        rr = run(truth, **kw)
        avg, mx, _ = rr['fu']
        print("%-22s %9.1fcm %9.1fcm" % (label, avg * 100, mx * 100))

    print()
    print("=== 6. ZUPT：车静止 10 秒，rf2o 自己在那儿漂 ===")
    print("这是实车最典型的场景：人工纠正位姿后原地待命，看着它慢慢跑掉。")
    still_truth = make_truth(T=20.0, still=10.0)
    print("%-16s %12s %12s %10s" % ("方式", "静止10s后偏移", "平均误差", "冻结次数"))
    print("-" * 56)
    for uz, label in ((False, '无 ZUPT'), (True, '有 ZUPT')):
        rr = run(still_truth, use_zupt=uz)
        h = rr['errs']['fu']
        drift = h[500] - h[0]        # 10s = 500 步
        print("%-16s %11.1fcm %11.1fcm %9d" %
              (label, drift * 100, rr['fu'][0] * 100, rr['n_zupt']))
    print()
    print("没有 ZUPT 时，融合老老实实跟着 rf2o 漂 —— 因为它分不清"
          "'环境看得准'和'自己算错了'。")
    print("有 ZUPT 时，底盘说没动就是没动，一帧都不跟。")

    print()
    print("=" * 50)
    avg, mx, _ = r['fu']
    rf_avg, rf_mx, _ = r['rf']
    bs_avg, bs_mx, _ = r['bs']
    print("结论:")
    print("  纯 rf2o  平均 %.1fcm / 突跳 %.1fcm（跳变直接进输出）" %
          (rf_avg * 100, r['jerk_rf'] * 100))
    print("  纯底盘   平均 %.1fcm（打滑一路累积）" % (bs_avg * 100))
    print("  融合     平均 %.1fcm / 突跳 %.1fcm" %
          (avg * 100, r['jerk_fu'] * 100))
    if r['jerk_fu'] < r['jerk_rf'] * 0.6:
        print("  突跳被压掉 %.0f%% -> 跳变门有效，参数可以用。" %
              ((1 - r['jerk_fu'] / max(r['jerk_rf'], 1e-6)) * 100))
    else:
        print("  注意: 突跳没压下来，检查门限和限幅。")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
