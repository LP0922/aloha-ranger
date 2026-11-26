#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""webui.py —— 网页版点位编辑台（轴向 + 通道 + 点位 + 自动路径）。

模型（和旧版 A/B/C 往返段完全不同）：

    轴向 θ  ──  车头前进方向，全图只定一次
    纵向通道 ──  平行于轴向的多条平行线，点位只能落在这些线上
    横移主线 ──  垂直于轴向的**唯一**一条直线，所有横移都发生在这条线上

        通道1      通道2      通道3
          │          │          │
    P1 ●──┤          │          │
          │    P2 ●──┤          │
          └────┼──────┼──────────┴──  横移主线（唯一，笔直）
               │      │
               ●      ●  P3

    点位顺序 P1 → P2 → P3，路径自动补齐：
        沿本通道直行 → 在主线上横移 → 沿目标通道直行

所以人只做三件事：定轴向 → 定横移线 → 点点位。路径不用画，由规则算出来。

画法约定：
    直行（+u）蓝实线   倒车（-u）棕虚线   横移（v 方向）绿点线

用法：
    python3 ~/iqr/webui.py                     # 默认 8080
    python3 ~/iqr/webui.py --port 8088 --name loop1
浏览器打开 http://<车IP>:8080

没有任何认证，只在可信局域网里用。
"""
import argparse
import base64
import json
import logging
import math
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission as M
import static_nav as SN


# ------------------------------------------------------------------ 全局状态
LOG = deque(maxlen=300)
BUSY = None            # 正在执行的动作名，None = 空闲
MISSION = None
RUNNER = None
SNAV = None            # static_nav.StaticNav 实例（网页「直达」用）
PUB_CMD = None
MAP_BLOB = None        # base64 后的栅格
MAP_INFO = None        # {ox, oy, res, w, h}
TFB = None
LOCK = threading.Lock()
MB_CLIENT = None       # move_base 的 action client（只在急停时 cancel 用）
MB_PROBE = {'alive': False, 'ts': 0.0}

SNAP_V = 0.35          # 点位吸附到已有通道的横向容差（m）
MIN_LEG = 0.05         # 短于这个长度的动作直接省略（m）
CH_PAD = 0.6           # 还没定主线时，通道线在首尾点外留的余量（m）
CH_MANUAL = 3.0        # 手画通道还没有点位时，默认往车头那侧画多长（m）


def mb_alive():
    """move_base 节点在不在 —— 决定 ① A->B 走哪种走法。

    在：① 交给 move_base（能绕障），②③ 仍然由网页自己发 /cmd_vel。
    不在：①②③ 全用自研控制器（闭环直行 + 倒车 + PARALLEL 横移）。

    move_base 和网页都会往 /cmd_vel 写，所以**任何一段开始前**都要先把
    move_base 的旧目标 cancel 掉（mb_cancel），否则 rviz 里手点的目标会
    和网页抢方向盘。① 段则是在 cancel 之后重新 send_goal，走的是同一条
    action 链路，不冲突。

    缓存 2 秒：/api/state 是 400ms 轮询，每次都查 master 会把 roscore 打满。
    """
    now = time.time()
    if now - MB_PROBE['ts'] < 2.0:
        return MB_PROBE['alive']
    MB_PROBE['ts'] = now
    try:
        import rosgraph
        pubs, subs, _ = rosgraph.Master('/iqr_webui_probe').getSystemState()
        names = set()
        topics = set()
        for t, who in pubs:
            topics.add(t)
            names.update(who)
        for _, who in subs:
            names.update(who)
        # 光有 /move_base 这个节点不够：进程在、但 action server 还没起
        # （正在加载地图）或者已经僵死时，Navigator() 会 wait_for_server
        # 卡满 20 秒，用户点了按钮以为死机。action server 一定会发
        # /move_base/status，拿它当"真的能用"的判据。
        MB_PROBE['alive'] = ('/move_base' in names
                             and '/move_base/status' in topics)
    except Exception:
        MB_PROBE['alive'] = False
    return MB_PROBE['alive']


def mb_client():
    """拿（或懒建）move_base 的 action client。失败返回 None。"""
    global MB_CLIENT
    if MB_CLIENT is not None:
        return MB_CLIENT
    try:
        from actionlib import SimpleActionClient
        from move_base_msgs.msg import MoveBaseAction
        c = SimpleActionClient('move_base', MoveBaseAction)
        if not c.wait_for_server(rospy.Duration(2.0)):
            return None
        MB_CLIENT = c
    except Exception:
        return None
    return MB_CLIENT


def mb_cancel(tag=''):
    """把 move_base 当前的活跃目标取消掉。

    网页要动车之前必须调一次：rviz 里点过目标、然后来网页点按钮，两边
    同时发 /cmd_vel 就是互相盖指令，车一顿一顿地抖。
    """
    if not mb_alive():
        return False
    c = mb_client()
    if c is None:
        LOG.append('%smove_base 有节点但 action 连不上' % (tag or ''))
        return False
    try:
        c.cancel_all_goals()
        if tag:
            LOG.append('%s已取消 move_base 原有目标' % tag)
        return True
    except Exception as e:
        LOG.append('取消失败：%s' % e)
        return False


class BufHandler(logging.Handler):
    """把 rospy 的日志顺手收一份给网页显示。"""

    def emit(self, record):
        try:
            LOG.append('%s %s' % (time.strftime('%H:%M:%S'), record.getMessage()))
        except Exception:
            pass


def attach_log_hook():
    """rospy.init_node 会重配日志、把之前挂的 handler 清掉，
    所以必须在 init 之后挂，否则一条 rospy.loginfo 都收不到。"""
    # 只挂 rosout：rospy 的日志会继续往 root 传，两边都挂就会打印两遍
    lg = logging.getLogger('rosout')
    lg.addHandler(BufHandler())
    lg.setLevel(logging.INFO)


# ------------------------------------------------------------------ 地图
def encode_map(msg):
    """裁到障碍包围盒 + 3m 边距，编码成 1 字节/格：
       0 = 未知（透明）  128 = 可通行  255 = 障碍
    """
    res = msg.info.resolution
    w0, h0 = msg.info.width, msg.info.height
    d = np.array(msg.data, dtype=np.int16).reshape(h0, w0)

    occ = d > 50
    ys, xs = np.where(occ)
    if len(xs) == 0:
        raise RuntimeError('地图里没有任何障碍格')
    m = int(3.0 / res)
    x0 = max(int(xs.min()) - m, 0)
    x1 = min(int(xs.max()) + m + 1, w0)
    y0 = max(int(ys.min()) - m, 0)
    y1 = min(int(ys.max()) + m + 1, h0)

    sub = d[y0:y1, x0:x1]
    out = np.zeros(sub.shape, dtype=np.uint8)
    out[sub == 0] = 128
    out[sub > 50] = 255

    info = {
        'ox': msg.info.origin.position.x + x0 * res,
        'oy': msg.info.origin.position.y + y0 * res,
        'res': res,
        'w': int(sub.shape[1]),
        'h': int(sub.shape[0]),
    }
    return info, base64.b64encode(out.tobytes()).decode('ascii')


# ------------------------------------------------------------------ 坐标系
def plan():
    """当前任务的空间模型：轴向 + 横移主线 + 纵向通道 + 点位。

    存在 mission_<name>.json 的 plan 字段里，和旧的 steps 并存但互不影响：
    旧 steps 是「A→B→C 往返段」，新模型完全不走那条路。
    """
    d = MISSION.data
    p = d.get('plan')
    if not isinstance(p, dict):
        p = {}
        d['plan'] = p
    if 'frame' not in p and d.get('axis'):
        # 老任务文件只有 axis（deg + a + b），直接升格成 frame
        ax = d['axis']
        p['frame'] = {'theta': float(ax.get('deg', 0.0)),
                      'ref': list(ax.get('a') or [0.0, 0.0]),
                      'u_shift': None,
                      'shift_a': None, 'shift_b': None}
    p.setdefault('frame', None)
    p.setdefault('channels', [])
    p.setdefault('points', [])
    return p


def _frame():
    return plan().get('frame')


def _r2(p):
    return [round(float(p[0]), 3), round(float(p[1]), 3)]


def uv(x, y, fr=None):
    """map 坐标 -> (u, v)。u 沿轴向（车头前进为正），v 垂直轴向（左正右负）。"""
    fr = fr or _frame()
    th = math.radians(fr['theta'])
    dx, dy = x - fr['ref'][0], y - fr['ref'][1]
    return (math.cos(th) * dx + math.sin(th) * dy,
            -math.sin(th) * dx + math.cos(th) * dy)


def xy(u, v, fr=None):
    """(u, v) -> map 坐标。"""
    fr = fr or _frame()
    th = math.radians(fr['theta'])
    c, s = math.cos(th), math.sin(th)
    return (fr['ref'][0] + c * u - s * v,
            fr['ref'][1] + s * u + c * v)


def map_uv_bounds():
    """地图四角投影到 (u,v)，得到通道要画多长。"""
    from math import inf
    if not MAP_INFO:
        return -10.0, 10.0, -10.0, 10.0
    xs = [MAP_INFO['ox'], MAP_INFO['ox'] + MAP_INFO['w'] * MAP_INFO['res']]
    ys = [MAP_INFO['oy'], MAP_INFO['oy'] + MAP_INFO['h'] * MAP_INFO['res']]
    us, vs = [], []
    for x in xs:
        for y in ys:
            u, v = uv(x, y)
            us.append(u)
            vs.append(v)
    return min(us), max(us), min(vs), max(vs)


def set_frame(a, b):
    """轴向 = a->b。重定轴向时旧点位按新轴重投影，物理位置保持不变。"""
    p = plan()
    old = p.get('frame')
    old_pts, old_shift = [], None
    if old:
        for pt in p['points']:
            old_pts.append(xy(pt['u'], pt['v'], old))
        if old.get('u_shift') is not None:
            old_shift = xy(old['u_shift'], 0.0, old)

    th = math.atan2(b[1] - a[1], b[0] - a[0])
    if math.hypot(b[0] - a[0], b[1] - a[1]) < 0.3:
        return False, '两点太近（<0.3m），定不出方向'

    p['frame'] = {'theta': round(math.degrees(th), 2),
                  'ref': _r2(a),
                  'u_shift': None, 'shift_a': None, 'shift_b': None}
    p['channels'] = []
    p['points'] = []
    MISSION.data['axis'] = {'deg': round(math.degrees(th), 2),
                            'a': _r2(a), 'b': _r2(b), 'auto': False}

    moved = 0
    for x, y in old_pts:
        u, v = uv(x, y)
        _place_point(u, v)
        moved += 1
    if old_shift:
        p['frame']['u_shift'] = round(uv(old_shift[0], old_shift[1])[0], 3)
    MISSION.save()
    LOG.append('轴向定为 %.2f°（参考点 %.2f, %.2f）'
               % (p['frame']['theta'], a[0], a[1]))
    if moved:
        LOG.append('  %d 个旧点位已按新轴重投影' % moved)
    return True, None


def set_shift(a, b):
    """横移主线：垂直于轴向的那一条直线。取两点 u 的均值作 u_shift。"""
    p = plan()
    if not p.get('frame'):
        return False, '先定轴向，横移线要垂直于轴向'
    ua, va = uv(a[0], a[1])
    ub, vb = uv(b[0], b[1])
    if math.hypot(ub - ua, vb - va) < 0.3:
        return False, '两点太近（<0.3m），定不出线'
    span = abs(ub - ua)
    p['frame']['u_shift'] = round((ua + ub) / 2.0, 3)
    p['frame']['shift_a'] = _r2(a)
    p['frame']['shift_b'] = _r2(b)
    MISSION.save()
    LOG.append('横移主线定在 u=%.2fm（沿轴偏移 %.2fm）'
               % (p['frame']['u_shift'], span / 2.0))
    if span > 0.8:
        ang = math.degrees(math.atan2(span, abs(vb - va) + 1e-9))
        LOG.append('  注意：两点沿轴差了 %.2fm，这条线歪了约 %.0f°，'
                   '横移会变成斜线；建议重画成垂直轴向' % (span, ang))
        return True, '这条线歪了 %.0f°，横移会走斜线' % ang
    return True, None


def _place_point(u, v):
    """按吸附规则放点：|v - 最近通道| <= SNAP_V 就并到那条通道，否则新建。"""
    p = plan()
    ch, best = None, 1e9
    for c in p['channels']:
        d = abs(c['v'] - v)
        if d < best:
            best, ch = d, c
    if ch is None or best > SNAP_V:
        ch = {'v': round(v, 3)}
        p['channels'].append(ch)
        p['channels'].sort(key=lambda c: c['v'])
        v = ch['v']
    else:
        v = ch['v']
    p['points'].append({'u': round(u, 3), 'v': round(v, 3)})
    return p['points'][-1]


def add_channel(x, y):
    """手画一条通道（竖线）。同一个位置再点一次 = 删掉它。

    以前通道只能靠"丢个点"顺带生出来，想先把通道定好再往里放点位做不到。
    手画的通道打 manual 标记：删点时不会被 prune 收走，plan_view 会给它
    一段默认长度，不然空通道在图上是一条零长线，看不见。
    """
    p = plan()
    if not p.get('frame'):
        return None, '先定轴向'
    v = uv(x, y)[1]
    for c in p['channels']:
        if abs(c['v'] - v) <= SNAP_V:
            if c.get('manual'):
                p['channels'].remove(c)
                prune_channels()
                MISSION.save()
                LOG.append('删掉了手画的通道 v=%.2fm' % c['v'])
                return c, None
            return None, '这个位置已经有通道（有点位在用），换个地方画'
    ch = {'v': round(v, 3), 'manual': True}
    p['channels'].append(ch)
    p['channels'].sort(key=lambda c: c['v'])
    MISSION.save()
    LOG.append('手画了一条通道 v=%.2fm' % ch['v'])
    return ch, None


def add_point(x, y):
    p = plan()
    if not p.get('frame'):
        return None, '先定轴向'
    u, v = uv(x, y)
    before = len(p['channels'])
    pt = _place_point(u, v)
    MISSION.save()
    n = len(p['points'])
    if len(p['channels']) > before:
        LOG.append('P%d 落在新通道 v=%.2f（第 %d 条）'
                   % (n, pt['v'], len(p['channels'])))
    else:
        LOG.append('P%d 吸附到通道 v=%.2f' % (n, pt['v']))
    return pt, None


def prune_channels():
    """删点之后把空通道收掉，避免界面上留一堆没点的线。

    手画的通道（manual）不算"空"：它就是用户特意立在那儿的，留着。
    """
    p = plan()
    used = set(round(pt['v'], 6) for pt in p['points'])
    keep = [c for c in p['channels']
            if round(c['v'], 6) in used or c.get('manual')]
    if len(keep) != len(p['channels']):
        p['channels'] = keep


# ------------------------------------------------------------------ 路径
# 每条腿用一种动作执行。车头朝向全程不变，所以横线上只允许"横移"，
# 通道上只允许"沿轴前后"。
CMD_LABEL = {'lateral': '横移循迹', 'nav': '导航前进', 'back': '后退'}


def _cmd(g, us):
    """这一腿交给哪个动作。

    · 横线（axis=v）→ lateral：沿主线横移，全图唯一允许横移的地方
    · 通道（axis=u）离横线更远 → nav：用 move_base 导航开到点
    · 通道朝横线走回来     → back：倒车直行
    """
    if g['axis'] == 'v':
        return 'lateral'
    return 'nav' if abs(g['to'][0] - us) > abs(g['from'][0] - us) else 'back'


def legs():
    """相邻点位之间自动补齐「直行 → 横移 → 直行」。

    两个点在同一条通道上就是一条纯直行；不同通道才绕主通道。
    返回的 kind：fwd（沿 +u 前进）/ back（沿 -u，需要倒车）/ shift（垂直轴向）
    另带 cmd：lateral / nav / back（见 _cmd）
    """
    p = plan()
    fr = p.get('frame')
    if not fr or fr.get('u_shift') is None:
        return []
    us = fr['u_shift']
    out = []
    pts = p['points']
    for i in range(len(pts) - 1):
        for g in _legs_between(pts[i], pts[i + 1], us, i + 1, i + 2):
            g['cmd'] = _cmd(g, us)
            # 规则隐含一个前提：点位都在横线的「车头那一侧」。落在背面时
            # 「远离横线」正好是 -u（倒着开）、「回来」是 +u（正着开），
            # 动作名和车头朝向打架 —— 标出来，别到现场才发现。
            if g['axis'] == 'u':
                du = g['to'][0] - g['from'][0]
                want = 1.0 if g['cmd'] == 'nav' else -1.0
                if du * want < 0:
                    g['odd'] = True
            out.append(g)
    return out


def _legs_between(a, b, us, ia, ib):
    out = []
    if abs(a['v'] - b['v']) <= 1e-6:
        if abs(a['u'] - b['u']) > MIN_LEG:
            out.append(_leg(a, b, 'u', ia, ib))
        return out
    if abs(a['u'] - us) > MIN_LEG:
        out.append(_leg(a, {'u': us, 'v': a['v']}, 'u', ia, ib))
    if abs(a['v'] - b['v']) > MIN_LEG:
        out.append(_leg({'u': us, 'v': a['v']},
                        {'u': us, 'v': b['v']}, 'v', ia, ib))
    if abs(b['u'] - us) > MIN_LEG:
        out.append(_leg({'u': us, 'v': b['v']}, b, 'u', ia, ib))
    return out


def _leg(a, b, axis, ia, ib):
    du, dv = b['u'] - a['u'], b['v'] - a['v']
    if axis == 'u':
        kind = 'fwd' if du >= 0 else 'back'
        dist = abs(du)
    else:
        kind = 'shift'
        dist = abs(dv)
    return {'kind': kind, 'axis': axis, 'dist': round(dist, 3),
            'from': [a['u'], a['v']], 'to': [b['u'], b['v']],
            'from_pt': ia, 'to_pt': ib}


def shift_v_range(p=None):
    """横移主线可用的 v 范围。

    画出来的那条线、以及「导航到横线上」允许给的目标，必须是同一段 ——
    否则会出现点上画得到、车却开不到（或反过来）的错觉。
    """
    p = p if p is not None else plan()
    fr = p.get('frame') or {}
    if fr.get('u_shift') is None:
        return None
    vs = [c['v'] for c in p.get('channels', [])]
    if vs:
        mid = (min(vs) + max(vs)) / 2.0
        half = max(0.9, (max(vs) - min(vs)) / 2.0 + 0.7)
        return (mid - half, mid + half)
    _u0, _u1, v0, v1 = map_uv_bounds()
    return (v0, v1)


def plan_view():
    """给前端画图用的完整几何（全部转成 map 坐标，前端不做三角变换）。"""
    p = plan()
    fr = p.get('frame')
    out = {'ready': bool(fr), 'snap': SNAP_V,
           'theta': None, 'ref': None, 'u_shift': None,
           'channels': [], 'shift': None, 'shift_v': None,
           'points': [], 'legs': [],
           'total': 0.0, 'n_ch': 0,
           'cmds': {'lateral': 0.0, 'nav': 0.0, 'back': 0.0},
           'n_odd': 0, 'behind': 0}
    if not fr:
        return out
    out['theta'] = fr['theta']
    out['ref'] = fr['ref']
    out['u_shift'] = fr.get('u_shift')

    u0, u1, v0, v1 = map_uv_bounds()
    us = fr.get('u_shift')

    # 通道（竖线）只画「有占点的那一侧」：从主线出发，到该通道最远的点为止。
    # 以前按整张地图的 u 范围画，每条线都贯穿全图、穿过主线再往另一头伸，
    # 满屏网格反而看不出哪条通道真的在用。
    ch_u = {}
    for pt in p['points']:
        ch_u.setdefault(round(pt['v'], 6), []).append(pt['u'])
    for c in p['channels']:
        us_l = ch_u.get(round(c['v'], 6), [])
        if us is None:
            if not us_l:
                continue
            a_u = min(us_l) - CH_PAD
            b_u = max(us_l) + CH_PAD
        elif not us_l:
            # 手画的通道还没有点位：先给一段默认长度，看得见才敢往里点
            if c.get('manual'):
                a_u, b_u = us, us + CH_MANUAL
            else:
                a_u = b_u = us            # 空通道只留一个交点，交给编号标注
        else:
            a_u, b_u = min(us, min(us_l)), max(us, max(us_l))
            pad = max(0.35, 0.10 * (b_u - a_u))
            if a_u < us - 1e-9:       # 只在「有点的那一侧」往外留一点余量
                a_u -= pad
            if b_u > us + 1e-9:
                b_u += pad
            if b_u - a_u < 1e-9:      # 点正好落在主线上，给个短头
                b_u = us + 0.6
        a, b = xy(a_u, c['v']), xy(b_u, c['v'])
        out['channels'].append({'v': c['v'], 'a': _r2(a), 'b': _r2(b),
                                'n': len(us_l), 'manual': bool(c.get('manual'))})
    out['n_ch'] = len(p['channels'])

    if us is not None:
        # 主线只在有通道的横向范围里画，不要贯穿整张图 —— 全长贯穿会把
        # 地图切成两半，比点位本身还显眼，反而看不清路径。
        vr = shift_v_range(p) or (v0, v1)
        vv0, vv1 = vr
        out['shift_v'] = [round(vv0, 3), round(vv1, 3)]
        a, b = xy(us, vv0), xy(us, vv1)
        out['shift'] = {'a': _r2(a), 'b': _r2(b)}




    chv = [c['v'] for c in p['channels']]
    for i, pt in enumerate(p['points']):
        x, y = xy(pt['u'], pt['v'])
        k = 0
        for j, cv in enumerate(chv):
            if abs(cv - pt['v']) < 1e-6:
                k = j + 1
                break
        out['points'].append({'i': i + 1, 'u': pt['u'], 'v': pt['v'],
                              'x': round(x, 3), 'y': round(y, 3), 'ch': k})

    total = 0.0
    summ = {'lateral': 0.0, 'nav': 0.0, 'back': 0.0}
    odd = 0
    for g in legs():
        a, b = xy(*g['from']), xy(*g['to'])
        total += g['dist']
        summ[g['cmd']] = round(summ[g['cmd']] + g['dist'], 3)
        if g.get('odd'):
            odd += 1
        out['legs'].append({'kind': g['kind'], 'dist': g['dist'],
                            'cmd': g['cmd'], 'cmd_label': CMD_LABEL[g['cmd']],
                            'odd': bool(g.get('odd')),
                            'a': _r2(a), 'b': _r2(b),
                            'from_i': g['from_pt'], 'to_i': g['to_pt']})
    out['total'] = round(total, 2)
    out['cmds'] = summ
    out['n_odd'] = odd
    out['behind'] = sum(1 for pt in p['points']
                        if us is not None and pt['u'] < us - 1e-6)
    return out


# ------------------------------------------------------------------ 执行
def ensure_runner():
    global RUNNER
    want_nav = mb_alive()

    if RUNNER is not None:
        # move_base 起停之后要跟着切 ① 的走法，否则要重启网页才生效
        if bool(RUNNER.nav_default) != want_nav:
            RUNNER.use_nav = want_nav
            RUNNER.nav_default = want_nav
            if want_nav and RUNNER.nav is None:
                try:
                    RUNNER.nav = M.Navigator()
                except Exception as e:
                    LOG.append('① 想交给 move_base，但它没响应（%s），'
                               '这个段还是闭环直行' % e)
                    RUNNER.use_nav = RUNNER.nav_default = False
            LOG.append('① 走法切换为：%s'
                       % ('move_base 导航（能绕障）'
                          if RUNNER.nav_default else '闭环直行'))
        return RUNNER

    r = M.Runner(MISSION, dry_run=False, no_delay=True, use_nav=want_nav)
    if not r.setup():
        LOG.append('定位没就绪（拿不到 map->base_link），任务没开始')
        return None
    RUNNER = r
    if want_nav and r.nav is None:
        LOG.append('① 想要 move_base 但没连上 action，这段退回闭环直行')
    LOG.append('① %s  ②③ 自研（倒车 / PARALLEL 横移）'
               % ('move_base 导航（能绕障）' if (want_nav and r.nav)
                  else '闭环直行，被挡会横移绕开'))
    return r


def run_bg(label, fn):
    """把一个**无参**动作丢到后台线程，同一时间只允许一个。"""
    global BUSY
    with LOCK:
        if BUSY:
            return False, '正在执行「%s」，先等它结束或按急停' % BUSY
        BUSY = label
    M.STOP.clear()

    def _w():
        global BUSY
        try:
            fn()
        except Exception as e:
            LOG.append('执行出错：%s' % e)
        finally:
            BUSY = None

    threading.Thread(target=_w, daemon=True).start()
    return True, '已开始：%s' % label


def run_task(label, fn):
    """把一个动作丢到后台线程，同一时间只允许一个。"""
    def _w():
        r = ensure_runner()
        if r is not None:
            fn(r)
    return run_bg(label, _w)


def ensure_snav():
    """静态导航实例（懒建）。建的时候要等 tf、拉地图，几秒。"""
    global SNAV
    if SNAV is not None:
        return SNAV
    n = SN.StaticNav()
    if not n.setup():
        LOG.append('静态导航没就绪：拿不到 map->base_link 或 /map')
        return None
    SNAV = n
    LOG.append('静态导航就绪（直线 + 横移，不用 move_base）')
    return n


def do_stop():
    M.STOP.set()
    # move_base 在跑的话，光发零速没用 —— 它下一帧（10Hz）就盖回来了。
    # 必须先把目标 cancel 掉，它才会停手。
    mb_cancel('急停：')
    t = Twist()
    try:
        for _ in range(20):
            PUB_CMD.publish(t)
            time.sleep(0.02)
    except Exception:
        pass
    LOG.append('急停：已置位并连发 20 帧零速')


# ------------------------------------------------------------------ HTTP
class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype='application/json; charset=utf-8'):
        if isinstance(body, str):
            body = body.encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except Exception:
            pass

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False))

    def do_GET(self):
        p = urlparse(self.path).path
        if p == '/':
            return self._send(200, HTML, 'text/html; charset=utf-8')
        if p == '/api/map':
            if MAP_BLOB is None:
                return self._json({'ok': False, 'why': '地图还没收到'}, 503)
            d = dict(MAP_INFO)
            d['data'] = MAP_BLOB
            return self._json(d)
        if p == '/api/state':
            pose = None
            try:
                t = TFB.lookup_transform('map', 'base_link', rospy.Time(0),
                                         rospy.Duration(0.05))
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                pose = [round(t.transform.translation.x, 3),
                        round(t.transform.translation.y, 3),
                        round(math.degrees(yaw), 1)]
            except Exception:
                pose = None
            mb = mb_alive()
            return self._json({
                'pose': pose,
                'plan': plan_view(),
                'busy': BUSY,
                'nav_mode': 'move_base' if mb else 'static',
                'mode_hint': ('move_base 在线' if mb else '自研控制器'),
                'name': MISSION.name,
                'log': list(LOG)[-60:],
            })
        return self._send(404, 'not found', 'text/plain')

    def do_POST(self):
        p = urlparse(self.path).path
        n = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(n) or b'{}')
        except Exception:
            body = {}

        try:
            if p == '/api/frame':
                a, b = body.get('a'), body.get('b')
                if not (a and b):
                    return self._json({'ok': False, 'why': '缺 a / b'}, 400)
                ok, why = set_frame([float(a[0]), float(a[1])],
                                    [float(b[0]), float(b[1])])
                return self._json({'ok': ok, 'why': why})
            if p == '/api/shift':
                a, b = body.get('a'), body.get('b')
                if not (a and b):
                    return self._json({'ok': False, 'why': '缺 a / b'}, 400)
                ok, why = set_shift([float(a[0]), float(a[1])],
                                    [float(b[0]), float(b[1])])
                return self._json({'ok': ok, 'why': why})
            if p == '/api/point':
                pt, why = add_point(float(body.get('x', 0)),
                                    float(body.get('y', 0)))
                return self._json({'ok': pt is not None, 'why': why})
            if p == '/api/channel':
                ch, why = add_channel(float(body.get('x', 0)),
                                      float(body.get('y', 0)))
                return self._json({'ok': ch is not None, 'why': why})
            if p == '/api/gotopt':
                # 导航去某个点位：走 static_nav（沿轴向直行 + 横移），
                # 正好就是"只能横移和前进后退"那个约束，不用 move_base。
                try:
                    i = int(body.get('i', 0)) - 1
                except Exception:
                    return self._json({'ok': False, 'why': '点位号不对'}, 400)
                pl = plan()
                if not (0 <= i < len(pl['points'])):
                    return self._json({'ok': False, 'why': '点位不存在'}, 400)
                if not pl.get('frame'):
                    return self._json({'ok': False, 'why': '先定轴向'}, 400)
                pt = pl['points'][i]
                gx, gy = xy(pt['u'], pt['v'])
                mb_cancel('导航前：')
                nav = ensure_snav()
                if nav is None:
                    return self._json({'ok': False,
                                       'why': '静态导航没就绪（缺 /map 或 map->base_link）'},
                                      503)

                def _go(gx=gx, gy=gy, i=i):
                    if not nav.go([(gx, gy)]):
                        LOG.append('导航去 P%d 未完成' % (i + 1))

                ok, msg = run_bg('导航去 P%d' % (i + 1), _go)
                return self._json({'ok': ok, 'msg': msg})
            if p == '/api/gotoline':
                # 导航到横移主线上的任意位置：u 恒等于 u_shift。
                # 点在哪不重要，先把落点投影到主线上再发车 —— 横移只能发生
                # 在这条线上，照点击位置直接给目标会变成斜着开。
                pl = plan()
                fr = pl.get('frame') or {}
                if not fr:
                    return self._json({'ok': False, 'why': '先定轴向'}, 400)
                us = fr.get('u_shift')
                if us is None:
                    return self._json({'ok': False, 'why': '先定横移线'}, 400)
                try:
                    v = float(body.get('v'))
                except Exception:
                    return self._json({'ok': False, 'why': '缺目标位置 v'}, 400)
                vr = shift_v_range(pl)
                vc = min(max(v, vr[0]), vr[1]) if vr else v
                gx, gy = xy(us, vc)
                mb_cancel('导航前：')
                nav = ensure_snav()
                if nav is None:
                    return self._json({'ok': False,
                                       'why': '静态导航没就绪（缺 /map 或 map->base_link）'},
                                      503)
                tag = '导航到横线 v=%.2f' % vc

                def _go(gx=gx, gy=gy, tag=tag):
                    if not nav.go([(gx, gy)]):
                        LOG.append(tag + ' 未完成')

                ok, msg = run_bg(tag, _go)
                return self._json({'ok': ok, 'msg': msg,
                                   'u': round(us, 3), 'v': round(vc, 3),
                                   'clamped': abs(vc - v) > 1e-6})
            if p == '/api/undo':
                pl = plan()
                if pl['points']:
                    pl['points'].pop()
                    prune_channels()
                    MISSION.save()
                    LOG.append('撤销了最后一个点，剩 %d 个' % len(pl['points']))
                return self._json({'ok': True})
            if p == '/api/delpoint':
                pl = plan()
                i = int(body.get('i', 0)) - 1
                if 0 <= i < len(pl['points']):
                    pl['points'].pop(i)
                    prune_channels()
                    MISSION.save()
                    LOG.append('删掉了 P%d，剩 %d 个' % (i + 1, len(pl['points'])))
                return self._json({'ok': True})
            if p == '/api/clear':
                pl = plan()
                pl['points'] = []
                pl['channels'] = []
                MISSION.data['steps'] = []
                MISSION.save()
                LOG.append('已清空点位 / 通道 / 旧往返段（轴向和横移线保留）')
                return self._json({'ok': True})
            if p == '/api/stop':
                do_stop()
                return self._json({'ok': True})
            if p == '/api/goto':
                try:
                    gx, gy = float(body['x']), float(body['y'])
                except Exception:
                    return self._json({'ok': False, 'why': '缺 x / y'}, 400)
                want_go = bool(body.get('go', True))
                if want_go:
                    mb_cancel('直达前：')
                nav = ensure_snav()
                if nav is None:
                    return self._json({'ok': False,
                                       'why': '静态导航没就绪（缺 /map 或 map->base_link）'},
                                      503)
                if not want_go:
                    try:
                        return self._json({'ok': True, 'plan': nav.plan([(gx, gy)])})
                    except Exception as e:
                        return self._json({'ok': False, 'why': str(e)}, 400)

                def _go():
                    if not nav.go([(gx, gy)]):
                        LOG.append('直达未完成')

                ok, msg = run_bg('直达 (%.2f, %.2f)' % (gx, gy), _go)
                return self._json({'ok': ok, 'msg': msg})
            if p == '/api/run':
                mb_cancel('段执行前：')
                i = int(body.get('i', 1)) - 1
                phase = body.get('phase') or None
                if i < 0 or i >= len(MISSION.steps):
                    return self._json({'ok': False, 'why': '段号不对'}, 400)
                step = dict(MISSION.steps[i])
                idx = i + 1
                if step.get('type') != 'rect_round':
                    return self._json({'ok': False, 'why': '这段不是往返换道'}, 400)
                label = {None: '段 %d 整段' % idx, 'fwd': '段 %d 直行' % idx,
                         'back': '段 %d 倒车' % idx,
                         'shift': '段 %d 横移' % idx,
                         'home': '段 %d 回 A' % idx}[phase]

                def _go(r, step=step, idx=idx, phase=phase):
                    ok = r.do_rect_round(idx, step, phase=phase)
                    LOG.append('%s %s' % (label, '完成' if ok else '失败'))

                ok, msg = run_task(label, _go)
                return self._json({'ok': ok, 'msg': msg})
        except Exception as e:
            # 前端传了 null / 字符串时 float() 会抛，不能让连接直接断掉
            LOG.append('请求出错（%s）：%s' % (p, e))
            return self._json({'ok': False, 'why': str(e)}, 500)
        return self._json({'ok': False, 'why': 'unknown'}, 404)


# ------------------------------------------------------------------ 页面
HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>点位编辑 / 路径</title>
<style>
  * { box-sizing: border-box; }
  html, body { height: 100%; margin: 0; }
  body { font: 13px/1.5 -apple-system, "Segoe UI", "Microsoft YaHei", sans-serif;
         color: #1d1d1f; background: #f2f2ef; }
  #app { display: flex; flex-direction: column; height: 100%; }
  header { display: flex; align-items: center; gap: 8px; padding: 8px 12px;
           background: #fff; border-bottom: 1px solid #dcdcd6; flex-wrap: wrap; }
  .title { font-weight: 600; font-size: 14px; margin-right: 2px; }
  .chip { padding: 3px 9px; border-radius: 999px; background: #f0efeb;
          color: #55554f; font-variant-numeric: tabular-nums; }
  .chip.ok { background: #e5f3e9; color: #1f6b3a; }
  .chip.wait { background: #fdf0d8; color: #8a5a00; }
  .spacer { flex: 1; }
  button { font: inherit; padding: 5px 10px; border-radius: 6px;
           border: 1px solid #cfcfc8; background: #fff; cursor: pointer; }
  button:hover:not(:disabled) { border-color: #9d9d94; }
  button:disabled { opacity: .45; cursor: not-allowed; }
  button.primary { background: #1b4f8f; border-color: #1b4f8f; color: #fff; }
  button.danger { background: #c0392b; border-color: #c0392b; color: #fff;
                  font-weight: 600; }
  main { flex: 1; display: flex; min-height: 0; }
  #view { position: relative; flex: 1; background: #e7e7e2; overflow: hidden; }
  #cv { position: absolute; inset: 0; display: block; cursor: crosshair; }
  #hint { position: absolute; left: 10px; bottom: 8px; color: #6b6b64;
          background: rgba(255,255,255,.85); padding: 3px 8px; border-radius: 6px;
          font-size: 12px; pointer-events: none; }
  #hint.warn { color: #8a5a00; background: rgba(253,240,216,.95); }
  aside { width: 340px; border-left: 1px solid #dcdcd6; background: #fff;
          display: flex; flex-direction: column; min-height: 0;
          overflow-y: auto; }
  aside section { padding: 10px 12px; border-bottom: 1px solid #eeeeea;
                  flex: 0 0 auto; }
  /* 整块侧栏可滚动：操作按钮 + 点位 + 路径 + 日志一屏放不下，
     不让中间那段自己缩成一条缝（路径会被日志挤掉） */
  aside section.grow { flex: 0 0 auto; }
  aside h3 { margin: 0 0 6px; font-size: 12px; font-weight: 600; color: #6b6b64;
             letter-spacing: .04em; }
  .step { padding: 8px 10px; border-radius: 8px; background: #eef4fd;
          color: #1b4f8f; margin-bottom: 8px; line-height: 1.45; }
  .step b { font-size: 14px; }
  .stat { color: #6b6b64; font-size: 12px; margin-bottom: 8px;
          font-variant-numeric: tabular-nums; }
  .row { display: flex; gap: 6px; }
  .row > * { flex: 1; }
  .grow { overflow-y: auto; min-height: 0; flex: 1; }
  .item { display: flex; align-items: center; gap: 6px; padding: 4px 2px;
          border-bottom: 1px dashed #f0efeb; font-variant-numeric: tabular-nums; }
  .item .k { font-weight: 600; width: 34px; }
  .item .v { flex: 1; color: #55554f; font-size: 12px; }
  .item button { padding: 1px 6px; font-size: 11px; color: #a33; }
  .legs { font-variant-numeric: tabular-nums; }
  .leg { display: flex; align-items: center; gap: 8px; padding: 5px 2px;
         font-size: 12px; color: #55554f; flex-wrap: wrap;
         border-bottom: 1px dashed #f4f3ee; }
  .leg .pair { font-weight: 600; color: #2c2c2a; min-width: 54px; }
  .lg { display: inline-flex; align-items: center; gap: 3px; }
  .lg i { width: 8px; height: 8px; border-radius: 2px; display: inline-block; }
  .lg.odd { color: #a33; }
  .lg.odd i { box-shadow: 0 0 0 1px #a33; }
  .cmdsum { display: flex; flex-wrap: wrap; gap: 10px; margin-top: 5px;
            padding: 5px 2px 0; font-size: 11.5px; color: #6b6b64;
            border-top: 1px solid #eeeeea; }
  .warnbox { margin-top: 6px; padding: 5px 7px; font-size: 11.5px;
             line-height: 1.45; color: #8a5a00; background: #fdf0d8;
             border-radius: 6px; }
  pre#log { margin: 0; height: 130px; overflow-y: auto; font-size: 11.5px;
            line-height: 1.45; color: #55554f; background: #fafaf7;
            border: 1px solid #eeeeea; border-radius: 8px; padding: 8px;
            white-space: pre-wrap; word-break: break-all; }
  .empty { color: #9d9d94; font-size: 12px; padding: 4px 2px; }
  .modes { display: grid; grid-template-columns: 1fr 1fr; gap: 6px;
           margin-bottom: 8px; }
  .modes .wide { grid-column: 1 / -1; }
</style>
</head>
<body>
<div id="app">
  <header>
    <span class="title">点位编辑</span>
    <span class="chip" id="cname">--</span>
    <span class="chip" id="cpose">位姿 --</span>
    <span class="chip" id="caxis">轴向 --</span>
    <span class="chip" id="cshift">横移线 --</span>
    <span class="spacer"></span>
    <button id="btnFit">缩放到点位</button>
    <button id="btnMap">全图</button>
    <button id="btnStop" class="danger">急停</button>
  </header>
  <main>
    <div id="view">
      <canvas id="cv"></canvas>
      <div id="hint">点一下加点位 · 滚轮缩放 · 按住拖动平移</div>
    </div>
    <aside>
      <section>
        <h3>操作</h3>
        <div class="modes">
          <button id="btnAxis">定轴向</button>
          <button id="btnShift">定横移线</button>
          <button id="btnPoint">加点位</button>
          <button id="btnChan">增加线</button>
          <button id="btnNav" class="wide">导航（点位 / 横线）</button>
        </div>
        <div class="step" id="step"><b>① 定轴向</b><br>点地图上两个点，连成车头前进方向</div>
        <div class="stat" id="stat">--</div>
        <div class="row" style="margin-bottom:6px">
          <button id="btnUndo">撤销点</button>
          <button id="btnClear">清空</button>
        </div>
        <div class="stat" style="margin:0">通道吸附容差 0.35 m</div>
      </section>
      <section class="grow">
        <h3>点位</h3>
        <div id="pts"></div>
        <h3 style="margin-top:12px">路径（自动）</h3>
        <div id="legs" class="legs"></div>
      </section>
      <section>
        <h3>日志</h3>
        <pre id="log"></pre>
      </section>
    </aside>
  </main>
</div>
<script>
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const S = { map: null, img: null, st: null, W: 0, H: 0,
            view: { cx: 0, cy: 0, s: 45 }, mode: 'idle', first: null,
            fits: true, didFit: false, sig: '',
            navT: null, navBusy: false };
let hover = null;

const COL = { fwd: '#185fa5', back: '#854f0b', shift: '#0f6e56', pt: '#c0392b',
              ch: '#185fa5', main: '#ba7517' };

function resize(){
  const r = cv.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  cv.width = Math.max(1, Math.round(r.width * dpr));
  cv.height = Math.max(1, Math.round(r.height * dpr));
  cv.style.width = r.width + 'px';
  cv.style.height = r.height + 'px';
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  S.W = r.width; S.H = r.height;
  draw();
}
window.addEventListener('resize', resize);

function w2s(x, y){ return [ (x - S.view.cx) * S.view.s + S.W / 2,
                             S.H / 2 - (y - S.view.cy) * S.view.s ]; }
function s2w(px, py){ return [ S.view.cx + (px - S.W / 2) / S.view.s,
                               S.view.cy - (py - S.H / 2) / S.view.s ]; }

function uvOf(x, y){
  const p = S.st && S.st.plan;
  if (!p || p.theta === null) return null;
  const th = p.theta * Math.PI / 180, c = Math.cos(th), s = Math.sin(th);
  const dx = x - p.ref[0], dy = y - p.ref[1];
  return [c * dx + s * dy, -s * dx + c * dy];
}
function xyOf(u, v){
  const p = S.st.plan, th = p.theta * Math.PI / 180;
  const c = Math.cos(th), s = Math.sin(th);
  return [p.ref[0] + c * u - s * v, p.ref[1] + s * u + c * v];
}

function fitMap(){
  if (!S.map) return;
  const m = S.map;
  const wm = m.w * m.res, hm = m.h * m.res;
  S.view.cx = m.ox + wm / 2;
  S.view.cy = m.oy + hm / 2;
  S.view.s = Math.min((S.W - 40) / Math.max(wm, .1), (S.H - 40) / Math.max(hm, .1));
  S.fits = true;
  draw();
}

function fitPlan(){
  const p = S.st && S.st.plan;
  const pts = [];
  if (p){
    (p.points || []).forEach(q => pts.push([q.x, q.y]));
    if (p.shift) pts.push(p.shift.a, p.shift.b);
  }
  if (S.st && S.st.pose) pts.push([S.st.pose[0], S.st.pose[1]]);
  if (pts.length < 2) return fitMap();
  let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  pts.forEach(q => { x0 = Math.min(x0, q[0]); x1 = Math.max(x1, q[0]);
                     y0 = Math.min(y0, q[1]); y1 = Math.max(y1, q[1]); });
  const mgn = 2.2;
  const wm = Math.max(x1 - x0, 1) + mgn * 2, hm = Math.max(y1 - y0, 1) + mgn * 2;
  S.view.cx = (x0 + x1) / 2;
  S.view.cy = (y0 + y1) / 2;
  S.view.s = Math.min((S.W - 60) / wm, (S.H - 60) / hm, 120);
  S.fits = false;
  draw();
}

function dot(x, y, r, fill, stroke){
  const p = w2s(x, y);
  ctx.beginPath();
  ctx.arc(p[0], p[1], r, 0, Math.PI * 2);
  ctx.fillStyle = fill; ctx.fill();
  if (stroke){ ctx.lineWidth = 1.5; ctx.strokeStyle = stroke; ctx.stroke(); }
}
function line(a, b, color, w, dash){
  const p = w2s(a[0], a[1]), q = w2s(b[0], b[1]);
  ctx.save();
  ctx.setLineDash(dash || []);
  ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]);
  ctx.strokeStyle = color; ctx.lineWidth = w; ctx.stroke();
  ctx.restore();
}
/* 线段两端的短横杠：让「横移主线」看起来是一条有端点的基准线，
   而不是一条延伸到无限的参考线。 */
function endTick(a, b, color){
  const p = w2s(a[0], a[1]), q = w2s(b[0], b[1]);
  const dx = q[0] - p[0], dy = q[1] - p[1];
  const L = Math.hypot(dx, dy) || 1;
  const nx = -dy / L * 5, ny = dx / L * 5;
  ctx.strokeStyle = color; ctx.lineWidth = 2;
  [p, q].forEach(z => {
    ctx.beginPath();
    ctx.moveTo(z[0] - nx, z[1] - ny);
    ctx.lineTo(z[0] + nx, z[1] + ny);
    ctx.stroke();
  });
}
function label(text, x, y, color, dx, dy, size, weight){
  const p = w2s(x, y);
  ctx.font = (weight || 500) + ' ' + (size || 12) + 'px -apple-system, "Segoe UI", sans-serif';
  ctx.textAlign = 'center';
  ctx.lineWidth = 3.5;
  ctx.strokeStyle = 'rgba(255,255,255,.94)';
  ctx.strokeText(text, p[0] + (dx || 0), p[1] + (dy || 0));
  ctx.fillStyle = color;
  ctx.fillText(text, p[0] + (dx || 0), p[1] + (dy || 0));
}

/* 带底色的标签：横线上的 v 值会和通道编号 C3、腿长 1.15m 撞在同一处，
   纯文字描白边压不住，加个白底小方块才读得清 */
function chipLabel(text, x, y, color, dx, dy){
  const p = w2s(x, y);
  const cx = p[0] + (dx || 0), cy = p[1] + (dy || 0);
  ctx.save();
  ctx.font = '600 11px -apple-system, "Segoe UI", sans-serif';
  const w = ctx.measureText(text).width + 12, h = 17;
  const x0 = cx - w / 2, y0 = cy - h / 2;
  ctx.beginPath();
  if (ctx.roundRect) ctx.roundRect(x0, y0, w, h, 4);
  else ctx.rect(x0, y0, w, h);
  ctx.fillStyle = 'rgba(255,255,255,.95)';
  ctx.fill();
  ctx.strokeStyle = color; ctx.lineWidth = 1; ctx.stroke();
  ctx.fillStyle = color;
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(text, cx, cy + 0.5);
  ctx.restore();
}

function draw(){
  ctx.clearRect(0, 0, S.W, S.H);
  if (!S.W) return;

  if (S.img && S.map){
    const m = S.map;
    const bl = w2s(m.ox, m.oy);
    const wpx = m.w * m.res * S.view.s, hpx = m.h * m.res * S.view.s;
    ctx.save();
    ctx.translate(bl[0], bl[1]);
    ctx.scale(1, -1);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(S.img, 0, 0, wpx, hpx);
    ctx.restore();
  }

  const p = S.st && S.st.plan;
  if (!p) return;

  (p.channels || []).forEach((c, i) => {
    if (!c.n && !c.manual) return;          // 空通道不画线，只留编号
    line(c.a, c.b, 'rgba(24,95,165,.07)', 13);
    line(c.a, c.b, c.manual ? 'rgba(24,95,165,.55)' : 'rgba(24,95,165,.28)',
         1.5, c.manual ? [5, 4] : null);
  });

  if (p.shift){
    line(p.shift.a, p.shift.b, 'rgba(107,107,100,.14)', 13);
    line(p.shift.a, p.shift.b, 'rgba(107,107,100,.75)', 2.5);
    endTick(p.shift.a, p.shift.b, 'rgba(107,107,100,.85)');
  }

  /* 通道编号标在「通道 × 主线」的交点上：主线是所有通道的共同锚点，
     编号跟着它走，任何缩放都能一眼对上侧栏里的 Cn。 */
  (p.channels || []).forEach((c, i) => {
    const h = xyOf(p.u_shift, c.v);
    label('C' + (i + 1), h[0], h[1], COL.ch, 0, -9, 11, 500);
  });

  (p.legs || []).forEach(g => {
    const col = COL[g.kind] || COL.fwd;
    const dash = g.kind === 'back' ? [7, 5] : (g.kind === 'shift' ? [2, 4] : null);
    line(g.a, g.b, col, 2.5, dash);
    if (g.dist * S.view.s > 52){
      const mx = (g.a[0] + g.b[0]) / 2, my = (g.a[1] + g.b[1]) / 2;
      label(g.dist.toFixed(2) + 'm', mx, my, col, 0, -8, 11, 400);
    }
  });

  (p.points || []).forEach((q, k) => {
    dot(q.x, q.y, 6.5, '#fff', COL.pt);
    dot(q.x, q.y, 3, COL.pt);
    label('P' + q.i, q.x, q.y, COL.pt, 0, k % 2 ? 17 : -14, 12, 600);
  });

  /* 导航模式下把可点的 P 圈出来，不然容易对着空地猛点 */
  if (S.mode === 'nav'){
    (p.points || []).forEach(q => {
      const s = w2s(q.x, q.y);
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.arc(s[0], s[1], 14, 0, Math.PI * 2);
      ctx.strokeStyle = 'rgba(192,57,43,.45)';
      ctx.lineWidth = 1.2;
      ctx.stroke();
      ctx.restore();
    });
  }

  /* 已发车的目标：红圈 + 十字，跑完由 refresh 撤掉 */
  if (S.navT){
    const t = w2s(S.navT[0], S.navT[1]);
    ctx.save();
    ctx.beginPath(); ctx.arc(t[0], t[1], 11, 0, Math.PI * 2);
    ctx.strokeStyle = 'rgba(192,57,43,.9)'; ctx.lineWidth = 2; ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(t[0] - 13, t[1]); ctx.lineTo(t[0] + 13, t[1]);
    ctx.moveTo(t[0], t[1] - 13); ctx.lineTo(t[0], t[1] + 13);
    ctx.strokeStyle = 'rgba(192,57,43,.55)'; ctx.lineWidth = 1;
    ctx.stroke();
    ctx.restore();
    dot(S.navT[0], S.navT[1], 3, '#c0392b');
    chipLabel(S.navT[2] ? ('目标 P' + S.navT[2]) : '目标',
              S.navT[0], S.navT[1], '#c0392b', 0, -22);
  }

  if (hover && p.ready){
    if (hover.line){
      const h = xyOf(hover.u, hover.v);
      dot(h[0], h[1], 6.5, 'rgba(192,57,43,.22)', 'rgba(192,57,43,.85)');
      chipLabel('v ' + hover.v.toFixed(2), h[0], h[1], '#c0392b', 0, 22);
    } else {
      const h = hover.ch ? xyOf(hover.u, hover.v) : [hover.x, hover.y];
      dot(h[0], h[1], 5, 'rgba(255,255,255,.7)', hover.ch ? COL.ch : '#9d9d94');
      if (hover.ch){
        label('C' + hover.ch.i, h[0], h[1], COL.ch, 14, 4, 11, 500);
      }
    }
  }

  if (S.first){
    dot(S.first[0], S.first[1], 5, '#7a3ea8');
    label(S.mode === 'axis' ? '轴向起点' : '线上点 1',
          S.first[0], S.first[1], '#7a3ea8', 0, -14, 11, 500);
  }

  if (S.st && S.st.pose){
    const q = S.st.pose, c = w2s(q[0], q[1]);
    const yaw = q[2] * Math.PI / 180;
    ctx.save();
    ctx.translate(c[0], c[1]);
    ctx.rotate(-yaw);
    ctx.beginPath();
    ctx.moveTo(13, 0); ctx.lineTo(-8, 7); ctx.lineTo(-4, 0); ctx.lineTo(-8, -7);
    ctx.closePath();
    ctx.fillStyle = '#d35400'; ctx.fill();
    ctx.lineWidth = 1.2; ctx.strokeStyle = '#fff'; ctx.stroke();
    ctx.restore();
  }
}

/* ---- 交互 ---- */
let drag = null;
cv.addEventListener('mousedown', e => { drag = { x: e.clientX, y: e.clientY, moved: 0 }; });
window.addEventListener('mouseup', e => {
  if (!drag) return;
  const moved = drag.moved;
  drag = null;
  if (moved > 4) return;
  const r = cv.getBoundingClientRect();
  const w = s2w(e.clientX - r.left, e.clientY - r.top);
  const p = S.st && S.st.plan;

  if (S.mode === 'axis' || S.mode === 'shift'){
    if (!S.first){ S.first = w; draw(); return; }
    const a = S.first;
    S.first = null;
    const url = S.mode === 'axis' ? '/api/frame' : '/api/shift';
    post(url, { a: a, b: w }).then(res => {
      S.mode = 'idle';
      if (!res.ok) alert(res.why || '没定成');
      refresh();
    });
    return;
  }

  if (S.mode === 'chan'){
    post('/api/channel', { x: w[0], y: w[1] }).then(res => {
      if (!res.ok) flash(res.why || '没加上');
      refresh();
    });
    return;
  }

  if (S.mode === 'nav'){
    const r2 = cv.getBoundingClientRect();
    const px = e.clientX - r2.left, py = e.clientY - r2.top;
    let best = null, bd = 1e9;
    ((p && p.points) || []).forEach(q => {
      const s = w2s(q.x, q.y);
      const d = Math.hypot(s[0] - px, s[1] - py);
      if (d < bd){ bd = d; best = q; }
    });
    if (best && bd <= 20){
      const ask = `让车导航去 P${best.i} ？\n\n目标 (${best.x.toFixed(2)}, `
        + `${best.y.toFixed(2)}) · 通道 C${best.ch} · u ${best.u.toFixed(2)}`;
      if (!confirm(ask)) return;
      post('/api/gotopt', { i: best.i }).then(res => {
        if (!res.ok) alert(res.why || res.msg || '没发出去');
        else { S.navT = [best.x, best.y, best.i, Date.now()]; flash(`已发车：导航去 P${best.i}`); }
        refresh();
      });
      return;
    }

    /* 没点中 P：落到横移主线上。横移只能发生在这条线，所以给的目标是
       点击位置在主线的投影，而不是点击点本身。 */
    if (!p || !p.ready){ flash('先定轴向'); return; }
    if (p.u_shift === null){ flash('还没有横移线：先在「定横移线」里画一条'); return; }
    const q = uvOf(w[0], w[1]);
    if (!q){ flash('先定轴向'); return; }
    let v = q[1];
    const vr = p.shift_v;
    let clipped = false;
    if (vr && (v < vr[0] || v > vr[1])){
      v = v < vr[0] ? vr[0] : vr[1];
      clipped = true;
    }
    const tp = xyOf(p.u_shift, v);
    const dst = (S.st && S.st.pose)
      ? Math.hypot(tp[0] - S.st.pose[0], tp[1] - S.st.pose[1]) : null;
    const ask = '让车导航到横移主线上这个位置？\n\n'
      + `u ${p.u_shift.toFixed(2)} m（主线） · v ${v.toFixed(2)} m\n`
      + `目标 (${tp[0].toFixed(2)}, ${tp[1].toFixed(2)})`
      + (dst === null ? '' : ` · 直线距离 ${dst.toFixed(2)} m`)
      + (clipped ? '\n\n（点击超出线端，已收到最近的线端）' : '');
    if (!confirm(ask)) return;
    post('/api/gotoline', { v: v }).then(res => {
      if (!res.ok) alert(res.why || res.msg || '没发出去');
      else {
        S.navT = [tp[0], tp[1], null, Date.now()];
        const vv = res.v !== undefined ? res.v : v;
        flash(`已发车：横移线 v=${vv.toFixed(2)}`
              + (res.clamped ? '（已收到线端）' : ''));
      }
      refresh();
    });
    return;
  }

  if (S.mode === 'point'){
    if (!p || !p.ready){ flash('先定轴向，再放点位'); return; }
    post('/api/point', { x: w[0], y: w[1] }).then(res => {
      if (!res.ok) alert(res.why || '没加上');
      refresh();
    });
    return;
  }
  /* 浏览态：点一下什么都不做，只能拖动 / 缩放 —— 免得手一滑就多个点位 */
});
window.addEventListener('mousemove', e => {
  const r = cv.getBoundingClientRect();
  if (drag){
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    drag.moved += Math.abs(dx) + Math.abs(dy);
    S.view.cx -= dx / S.view.s;
    S.view.cy += dy / S.view.s;
    drag.x = e.clientX; drag.y = e.clientY;
    S.fits = false;
    draw();
    return;
  }
  const p = S.st && S.st.plan;
  if (!p || !p.ready || S.mode === 'axis' || S.mode === 'shift'){
    hover = null; return;
  }
  const w = s2w(e.clientX - r.left, e.clientY - r.top);
  const q = uvOf(w[0], w[1]);

  if (S.mode === 'nav'){
    /* 导航模式：预览的是「落在横移线上的位置」，不是鼠标本身 ——
       否则看着点在那，车实际去的是线上投影，落差会让人以为点歪了。 */
    if (!q || p.u_shift === null){ hover = null; draw(); return; }
    const px = e.clientX - r.left, py = e.clientY - r.top;
    let nearP = false;
    (p.points || []).forEach(t => {
      const s = w2s(t.x, t.y);
      if (Math.hypot(s[0] - px, s[1] - py) <= 20) nearP = true;
    });
    if (nearP){ hover = null; draw(); return; }
    let v = q[1];
    if (p.shift_v) v = Math.min(Math.max(v, p.shift_v[0]), p.shift_v[1]);
    hover = { x: w[0], y: w[1], u: p.u_shift, v: v, ch: null, line: true };
    draw();
    return;
  }

  let ch = null, bd = 1e9;
  (p.channels || []).forEach((c, i) => {
    const d = Math.abs(c.v - q[1]);
    if (d < bd){ bd = d; ch = { i: i + 1, v: c.v }; }
  });
  const snap = ch && bd <= p.snap;
  hover = { x: w[0], y: w[1], u: q[0], v: snap ? ch.v : q[1], ch: snap ? ch : null };
  draw();
});
cv.addEventListener('wheel', e => {
  e.preventDefault();
  const r = cv.getBoundingClientRect();
  const before = s2w(e.clientX - r.left, e.clientY - r.top);
  const k = e.deltaY < 0 ? 1.15 : 1 / 1.15;
  S.view.s = Math.max(4, Math.min(400, S.view.s * k));
  const after = s2w(e.clientX - r.left, e.clientY - r.top);
  S.view.cx += before[0] - after[0];
  S.view.cy += before[1] - after[1];
  S.fits = false;
  draw();
}, { passive: false });

/* ---- 网络 ---- */
async function post(url, body){
  return fetch(url, { method: 'POST',
                      headers: { 'Content-Type': 'application/json' },
                      body: JSON.stringify(body || {}) }).then(r => r.json());
}
async function loadMap(){
  const m = await fetch('/api/map').then(r => r.json());
  if (m.ok === false){ setTimeout(loadMap, 1000); return; }
  S.map = m;
  const bin = atob(m.data), n = m.w * m.h;
  const img = document.createElement('canvas');
  img.width = m.w; img.height = m.h;
  const ic = img.getContext('2d');
  const id = ic.createImageData(m.w, m.h);
  for (let i = 0; i < n; i++){
    const v = bin.charCodeAt(i), p = i * 4;
    if (v === 0){ id.data[p + 3] = 0; }
    else if (v === 255){
      id.data[p] = 45; id.data[p + 1] = 45; id.data[p + 2] = 45; id.data[p + 3] = 255;
    } else {
      id.data[p] = 247; id.data[p + 1] = 246; id.data[p + 2] = 241; id.data[p + 3] = 255;
    }
  }
  ic.putImageData(id, 0, 0);
  S.img = img;
  if (S.fits) fitMap(); else draw();
}

function stepText(p){
  if (!p.ready) return ['① 定轴向',
      '点地图上两个点，连成车头前进方向'];
  if (p.u_shift === null) return ['② 定横移主线',
      '点两个点，画一条垂直于轴向的横线；所有横移只走这条线'];
  if (!p.points.length) return ['③ 加点位',
      '点地图加点位，靠近已有通道会自动吸附过去'];
  return ['点位已就绪',
      '继续点图加点位；路径只有三种动作：横线横移、远离横线导航前进、回来后退'];
}

async function refresh(){
  const st = await fetch('/api/state').then(r => r.json());
  S.st = st;
  const p = st.plan;

  /* 目标标记：发车后一直亮着，等任务结束（busy 由有到无）才撤掉。
     否则跑完了还挂个红圈，容易被当成下一个目标。
     万一任务根本没起来（busy 一直是空的），10 分钟后也自动撤。 */
  if (S.navT){
    if (st.busy) S.navBusy = true;
    else if (S.navBusy){ S.navT = null; S.navBusy = false; }
    else if (S.navT[3] && Date.now() - S.navT[3] > 600000){ S.navT = null; }
  }

  document.getElementById('cname').textContent = st.name;
  document.getElementById('cpose').textContent = st.pose
      ? `(${st.pose[0].toFixed(2)}, ${st.pose[1].toFixed(2)}) ${st.pose[2].toFixed(0)}°`
      : '位姿 丢失';

  const ca = document.getElementById('caxis');
  ca.textContent = p.ready ? `轴向 ${p.theta.toFixed(1)}°` : '轴向 未定';
  ca.className = 'chip ' + (p.ready ? 'ok' : 'wait');

  const cs = document.getElementById('cshift');
  cs.textContent = p.u_shift === null ? '横移线 未定'
      : `横移线 u=${p.u_shift.toFixed(2)}m`;
  cs.className = 'chip ' + (p.u_shift === null ? 'wait' : 'ok');

  const stp = stepText(p);
  const step = document.getElementById('step');
  if (S.mode !== 'idle'){
    const two = S.first ? '点第 2 个点' : '点第 1 个点';
    step.innerHTML = ({
      axis: `<b>定轴向 · ${two}</b><br>两点连线的方向 = 车头前进方向`,
      shift: `<b>定横移线 · ${two}</b><br>画一条垂直于轴向的线，横移只在这条线上发生`,
      point: '<b>加点位</b><br>点地图放点，靠近已有通道（≤0.35m）会吸附上去',
      chan: '<b>增加线 · 通道竖线</b><br>点一下立一条竖线；同一条上再点一次就删掉',
      nav: '<b>导航去点位 / 横线</b><br>点 P 点 = 去该点位；点别处 = 落到横移线上的那个位置'
    })[S.mode];
  } else {
    step.innerHTML = `<b>${stp[0]}</b><br>${stp[1]}`;
  }

  document.getElementById('stat').textContent =
      `${p.points.length} 个点位 · ${p.n_ch} 条通道 · 路径 ${p.total.toFixed(2)} m`;

  paintModes();
  document.getElementById('btnShift').disabled = !p.ready;
  document.getElementById('btnPoint').disabled = !p.ready;
  document.getElementById('btnChan').disabled = !p.ready;
  /* 有点位可以去，有横移线也可以只去线上某处 —— 两种都算可用 */
  document.getElementById('btnNav').disabled =
      !p.ready || !(p.points.length || p.u_shift !== null);

  const box = document.getElementById('pts');
  const lg = document.getElementById('legs');
  /* 每 500ms 全量重建列表会让「删」按钮在鼠标下抖动、点击丢概率。
     只有几何真的变了才重建。 */
  const sig = JSON.stringify([p.points, p.channels.length, p.u_shift, p.theta]);
  if (sig !== S.sig){
    S.sig = sig;
    box.innerHTML = '';
    if (!p.points.length){
      box.innerHTML = '<div class="empty">还没有点位</div>';
    }
    p.points.forEach(q => {
      const d = document.createElement('div');
      d.className = 'item';
      d.innerHTML = `<span class="k">P${q.i}</span>
        <span class="v">C${q.ch} · u ${q.u.toFixed(2)} · v ${q.v.toFixed(2)}</span>
        <button data-i="${q.i}">删</button>`;
      box.appendChild(d);
    });
    box.querySelectorAll('button').forEach(b => {
      b.onclick = () => post('/api/delpoint', { i: Number(b.dataset.i) }).then(refresh);
    });

    lg.innerHTML = '';
    if (!p.legs.length){
      lg.innerHTML = '<div class="empty">' +
        (p.u_shift === null ? '定完横移线后自动生成路径' : '还缺点位') + '</div>';
    }
    const name = { lateral: '横移', nav: '导航前进', back: '后退' };
    /* 一段「A 到 B」可能由 3 条腿组成，逐行摊开会让人以为走了 3 趟。
       按点对聚合，一行读完「后退 1.8m → 横移 2.9m → 导航前进 1.5m」，
       这正是车要按顺序执行的三个动作。 */
    const groups = [];
    p.legs.forEach(g => {
      const k = g.from_i + '>' + g.to_i;
      let grp = groups[groups.length - 1];
      if (!grp || grp.k !== k) groups.push(grp = { k: k, legs: [] });
      grp.legs.push(g);
    });
    groups.forEach(grp => {
      const d = document.createElement('div');
      d.className = 'leg';
      const parts = grp.legs.map(g =>
        `<span class="lg${g.odd ? ' odd' : ''}" title="${g.cmd_label}">`
        + `<i style="background:${COL[g.kind]}"></i>${name[g.cmd]} `
        + `${g.dist.toFixed(1)}m</span>`).join('');
      d.innerHTML = `<span class="pair">P${grp.legs[0].from_i}→P${grp.legs[0].to_i}</span>${parts}`;
      lg.appendChild(d);
    });

    const cm = p.cmds || {};
    if (p.legs.length){
      const sum = document.createElement('div');
      sum.className = 'cmdsum';
      sum.innerHTML = `<span>横移 ${(cm.lateral || 0).toFixed(1)}m</span>
        <span>导航前进 ${(cm.nav || 0).toFixed(1)}m</span>
        <span>后退 ${(cm.back || 0).toFixed(1)}m</span>`;
      lg.appendChild(sum);
    }
    if (p.behind){
      const w = document.createElement('div');
      w.className = 'warnbox';
      w.textContent = `有 ${p.behind} 个点在横线的"背面"（u < 横移线），`
        + `那边"远离横线"正好是倒着走的方向，导航前进会和车头打架`;
      lg.appendChild(w);
    }
  }

  paintHint();

  if (!S.didFit && (p.points.length || p.shift)){
    S.didFit = true;
    fitPlan();
  }

  const log = document.getElementById('log');
  log.textContent = st.log.join('\n');
  log.scrollTop = log.scrollHeight;

  draw();
}

document.getElementById('btnStop').onclick = () => post('/api/stop').then(refresh);
document.getElementById('btnUndo').onclick = () => post('/api/undo').then(refresh);
document.getElementById('btnClear').onclick = () => {
  if (confirm('清空所有点位、通道和旧的往返段？轴向和横移线会保留')) {
    post('/api/clear').then(refresh);
  }
};
document.getElementById('btnFit').onclick = () => fitPlan();
document.getElementById('btnMap').onclick = () => fitMap();

const MODE_BTN = { axis: 'btnAxis', shift: 'btnShift', point: 'btnPoint',
                   chan: 'btnChan', nav: 'btnNav' };
function setMode(m){
  S.mode = (S.mode === m) ? 'idle' : m;
  S.first = null;
  hover = null;
  paintModes();
  refresh();
}
function paintModes(){
  Object.keys(MODE_BTN).forEach(k => {
    const b = document.getElementById(MODE_BTN[k]);
    if (b) b.className = (S.mode === k ? 'primary' : '')
        + (k === 'nav' ? ' wide' : '');
  });
}
Object.keys(MODE_BTN).forEach(k => {
  const b = document.getElementById(MODE_BTN[k]);
  if (b) b.onclick = () => setMode(k);
});

function paintHint(){
  if (S.flashUntil && Date.now() < S.flashUntil) return;   // 提示别被轮询冲掉
  const t = { axis: '定轴向：点两个点，连线方向 = 车头前进方向',
              shift: '定横移线：点两个点，画一条垂直于轴向的线',
              point: '加点位：点地图放一个点，靠近已有通道会自动吸附',
              chan: '增加线：点一下画一条通道竖线；同一个位置再点一次删掉它',
              nav: '导航：点 P 点 = 去点位；点别处 = 落到横移线上的那个位置' }[S.mode];
  const h = document.getElementById('hint');
  h.textContent = t || '浏览：点地图不会加任何东西 · 滚轮缩放 · 按住拖动平移';
  h.classList.remove('warn');
}

let flashT = null;
function flash(msg){
  const h = document.getElementById('hint');
  h.textContent = msg;
  h.classList.add('warn');
  S.flashUntil = Date.now() + 2800;
  clearTimeout(flashT);
  flashT = setTimeout(() => { S.flashUntil = 0; paintHint(); }, 2800);
}

resize();
loadMap();
refresh();
setInterval(refresh, 500);
</script>
</body>
</html>
"""


# ------------------------------------------------------------------ main
class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        """浏览器刷新/切页会把连接直接掐了，这是常态，别打一屏 traceback。"""
        et = sys.exc_info()[0]
        if et in (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            return
        ThreadingHTTPServer.handle_error(self, request, client_address)


def main():
    global MISSION, PUB_CMD, TFB, MAP_BLOB, MAP_INFO

    ap = argparse.ArgumentParser(description='网页版点位编辑台')
    ap.add_argument('--name', default='loop1', help='任务名，读写 mission_<name>.json')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--host', default='0.0.0.0')
    a = ap.parse_args()

    rospy.init_node('webui', anonymous=False)
    attach_log_hook()
    MISSION = M.Mission(a.name)
    PUB_CMD = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    TFB = Buffer()
    TransformListener(TFB)

    def on_map(msg):
        global MAP_BLOB, MAP_INFO
        try:
            MAP_INFO, MAP_BLOB = encode_map(msg)
            LOG.append('地图就绪：%dx%d 格（%.1f x %.1f m）'
                       % (MAP_INFO['w'], MAP_INFO['h'],
                          MAP_INFO['w'] * MAP_INFO['res'],
                          MAP_INFO['h'] * MAP_INFO['res']))
        except Exception as e:
            LOG.append('地图解析失败：%s' % e)

    # map_server 是 latched 发布，订阅上来自动收到最后一帧（latch 是发布端
    # 的属性，rospy.Subscriber 没有这个参数）
    rospy.Subscriber('/map', OccupancyGrid, on_map, queue_size=1)

    pl = plan()
    LOG.append('已载入：%d 个点位 / %d 条通道%s'
               % (len(pl['points']), len(pl['channels']),
                  '' if pl['frame'] else '（还没定轴向）'))

    srv = Server((a.host, a.port), Handler)
    # Ctrl+C 走 rospy 的信号处理，serve_forever 不认；挂到 on_shutdown 上
    # 才能真的退出来，否则端口一直被占着，下次启动报 Address already in use
    rospy.on_shutdown(srv.shutdown)
    print('=' * 56)
    print('点位编辑台已启动')
    print('  任务文件：%s' % MISSION.path)
    print('  %d 个点位 / %d 条通道' % (len(pl['points']), len(pl['channels'])))
    for ip in _ips():
        print('  打开：http://%s:%d' % (ip, a.port))
    print('  Ctrl+C 结束')
    print('=' * 56)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        rospy.signal_shutdown('webui exit')
        srv.server_close()


def _ips():
    out = []
    try:
        import socket
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        out.append(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    return out or ['localhost']


if __name__ == '__main__':
    main()
