#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_shift_mid.py —— 长距离横移"分段 + 中途修正"的离线验证。

不依赖 ROS、不发话题、车不动。三件事：

1) 校验 mission.Shifter._mid_perp 的 2x2 分解：随便给几组 (yaw_ref, th_w,
   perp)，解出来的 (前后 S, 侧向 L) 走完之后 y 残差该归零。这是整个改动里
   唯一一处推导，写错就是"修反方向"，所以单独测。

2) 复现 15:05 那次 2.35m 横移：车头随距离线性变歪（PARALLEL 四轮横滚同步
   不了）。注意漂移是**单向**的 —— theta=+90° 时只有在 dyaw 变负、补偿角
   theta-dyaw 撞上 89.90° 舵角上限之后，世界系方向才开始偏，所以每米带出
   sin(|dyaw|+0.1°) 的 y 漂移。theta=+90 配 dyaw 变负，正是 15:05 那次。

3) 对比"一口气走完"和"每 0.70m / 车头歪 1.5° 就停一下修正"的末尾误差。

实测依据（~/.ros/log/webui.log 15:04:56~15:05:19）：
    平移 2.350m，方向 90.0°
    15:05:02  车头歪了 -3.0°
    15:05:19  朝向偏了 -8.0°，中止；progress 2.477，y 偏 -0.205m

用法：python3 t_shift_mid.py
"""
import math

# 与 mission.py 顶部一致
SHIFT_SEG = 0.70
SHIFT_SEG_MIN = 0.25
SHIFT_MID_YAW = 2.0
SHIFT_MID_PERP = 0.030
SHIFT_MID_STEP = 0.12
SHIFT_YAW_MAX = 8.0
SHIFT_TOL = 0.03
STEER_LIM = 89.90

# 侧移时车头变歪的速率（度 / 米）。15:05 那次 2.35m 走到 8°，扣掉原地
# 转过的部分取 2.6°/m，比实测略保守。
K_YAW = 2.60


# ---------------------------------------------------------------- 1. 分解
def mid_perp(perp, yaw_ref, th_w, lim=SHIFT_MID_STEP):
    """与 Shifter._mid_perp 完全一致的解算（只算，不执行）。"""
    fx, fy = math.cos(yaw_ref), math.sin(yaw_ref)
    lx, ly = -math.sin(yaw_ref), math.cos(yaw_ref)
    nx, ny = -math.sin(th_w), math.cos(th_w)
    dx, dy = -perp * nx, -perp * ny
    det = lx * fy - ly * fx
    L = (dx * fy - dy * fx) / det
    S = (lx * dy - ly * dx) / det
    return max(-lim, min(lim, L)), max(-lim, min(lim, S))


def check_decompose():
    print("① y 偏分解校验（L=车体左右，S=车头前后，走完残差应≈0）")
    bad = 0
    for yaw_ref_deg, theta_deg in [(0, 90), (0, -90), (0, 45), (0, -135),
                                   (-149, 90), (-149, -90), (33, 61)]:
        yaw_ref = math.radians(yaw_ref_deg)
        th_w = yaw_ref + math.radians(theta_deg)
        nx, ny = -math.sin(th_w), math.cos(th_w)
        for perp in (0.03, -0.03, 0.10, -0.08):
            L, S = mid_perp(perp, yaw_ref, th_w)
            fx, fy = math.cos(yaw_ref), math.sin(yaw_ref)
            lx, ly = -math.sin(yaw_ref), math.cos(yaw_ref)
            mx, my = L * lx + S * fx, L * ly + S * fy
            left = -perp - (mx * nx + my * ny)
            clipped = abs(L) > SHIFT_MID_STEP - 1e-9 or \
                abs(S) > SHIFT_MID_STEP - 1e-9
            ok = abs(left) < 0.002 or clipped
            bad += 0 if ok else 1
            print("   yaw %4d° theta %5d° perp %+5.1fcm -> L %+5.1fcm "
                  "S %+5.1fcm  残差 %+5.1fcm%s%s"
                  % (yaw_ref_deg, theta_deg, perp * 100, L * 100, S * 100,
                     left * 100, '（撞 12cm 上限，下一轮收）' if clipped else '',
                     '' if ok else '  ← 不对'))
    print("   => %s\n" % ('全部通过' if bad == 0 else '有 %d 组不一致！' % bad))
    return bad == 0


# ---------------------------------------------------------------- 2. 仿真
def simulate(d=2.35, theta_deg=90.0, segments=True, k_yaw=-K_YAW,
             fix_yaw_res=0.2, fix_perp_res=0.005, verbose=False):
    """跑一次横移，返回 dict(结果/耗时/停车数/末尾 y 偏/末尾车头/最大 y 偏)。

    k_yaw 带符号：theta=+90° 时车头往负方向歪才会让补偿角撞上限，所以默认
    负值。fix_*_res 是"修正也做不到 0"的残余（角度 deg、距离 m）。
    """
    theta = math.radians(theta_deg)
    lim = math.radians(STEER_LIM)
    dyaw = 0.0
    perp = 0.0
    prog = 0.0
    t = 0.0
    stops = 0
    seg = min(SHIFT_SEG, d) if segments else d
    last_fix = -1.0
    res = '完成'
    max_perp = 0.0
    step_m = 0.01

    while prog < d - SHIFT_TOL and t < 300:
        dyaw_deg = math.degrees(dyaw)

        # ---- 要不要停下修正 ----
        if segments and d - prog > SHIFT_SEG_MIN and prog > 0.12:
            why = ''
            if prog >= seg - 0.02:
                why = '分段'
            elif abs(dyaw_deg) > SHIFT_MID_YAW:
                why = '车头歪'
            elif abs(perp) > SHIFT_MID_PERP and prog - last_fix > 0.08:
                why = 'y 偏'
            if why:
                if verbose:
                    print("     %5.2fm 停（%s）：y %+5.1fcm 车头 %+5.1f°"
                          % (prog, why, perp * 100, dyaw_deg))
                # 停车 0.7s + 摆正 0.6s + 前后挪 0.5s
                dyaw = math.radians(math.copysign(fix_yaw_res, dyaw))
                perp = perp * 0.10 + fix_perp_res
                stops += 1
                t += 1.8
                seg = prog + SHIFT_SEG
                last_fix = prog
                continue

        if abs(dyaw_deg) > SHIFT_YAW_MAX:
            res = '中止（车头歪 %.1f°）' % dyaw_deg
            break

        # ---- 一个控制周期 1cm ----
        cmd = max(-lim, min(lim, theta - dyaw))    # 补偿角，撞 89.90° 上限
        err = (dyaw + cmd) - theta                 # 世界系方向偏差
        prog += step_m * math.cos(err)
        perp += step_m * math.sin(err)
        dyaw += math.radians(k_yaw) * step_m
        t += step_m / 0.16
        max_perp = max(max_perp, abs(perp))

    return dict(res=res, t=t, stops=stops, perp=perp,
                yaw=math.degrees(dyaw), max_perp=max_perp)


def main():
    ok = check_decompose()

    print("② 2.35m 纯侧移（车头按 %.1f°/m 往负方向歪，与 15:05 一致）" % K_YAW)
    print("   %-24s %7s %5s %9s %10s %8s"
          % ('走法', '耗时', '停车', '末尾y偏', '过程最大y偏', '末尾车头'))
    rows = []
    for name, seg in [('一口气走完（老代码）', False),
                      ('分段 + 中途修正', True)]:
        r = simulate(segments=seg)
        rows.append((name, r))
        print("   %-24s %6.1fs %5d %8.1fcm %9.1fcm %7.1f°  %s"
              % (name, r['t'], r['stops'], r['perp'] * 100,
                 r['max_perp'] * 100, r['yaw'],
                 '' if r['res'] == '完成' else r['res']))

    print("\n③ 分段明细")
    simulate(segments=True, verbose=True)

    seg_res = rows[1][1]
    old_res = rows[0][1]
    print("\n结论：一口气走完 末尾 y 偏 %.0fcm、车头 %.1f°%s；"
          % (old_res['perp'] * 100, old_res['yaw'],
             ('，直接' + old_res['res']) if old_res['res'] != '完成' else ''))
    print("      分段修正  末尾 y 偏 %.0fcm、车头 %.1f°、过程最大 %.0fcm，"
          "多花 %.1fs（%d 次停车）。"
          % (seg_res['perp'] * 100, seg_res['yaw'],
             seg_res['max_perp'] * 100, seg_res['t'] - old_res['t'],
             seg_res['stops']))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
