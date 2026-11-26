#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""start_all.py —— 一键拉起"非 ROS"这一半：4 个 Python 节点 + 全套自检

【分工，先看清楚】
  本脚本全程不调用 roscore / roslaunch / rosrun / rosnode / rostopic 这些
  ROS 命令行工具。ROS 那一半（roscore、雷达驱动、map_server、move_base、
  底盘节点、rviz）全在另外两个脚本里，由你手动分步跑：

      ros_1_core_lidar.sh    roscore + Livox 驱动 + pointcloud_to_laserscan + rf2o
      ros_2_nav.sh           map_server + move_base + ranger_base_node + rviz

  为什么这么拆：roslaunch 一旦某个节点起不来会整个进程组退出，rviz 没
  DISPLAY、底盘没 CAN、地图路径写错都会连带把别的节点一起干掉。拆开之后
  它崩只崩它自己那一半，这边 4 个节点照常活着，重跑那一半就行；反过来这边
  某个节点死了也只死一个 tmux 会话，重跑本脚本会自动补齐。

【本脚本启动的 4 个节点】
  filt   scan_median_filter.py _window:=3     激光中值滤波 -> /scan_filtered
  fuse   odom_fusion.py                        轮速+激光融合 -> /odom, odom->base_link
  loc    scan_loc.py                           扫描对静态地图定位 -> map->odom
  ui     webui.py --port 8080                  网页标点 + 单步执行 + 急停

【顺序不能乱】
  /scan -> filt -> /scan_filtered -> rf2o 与 loc
  rf2o -> /odom_rf2o -> fuse -> /odom 和 odom->base_link
  loc 要 odom->base_link 才发 map->odom；map_server 的 /map 没来之前它只
  待命，不报错，等 ros_2_nav.sh 起了 /map 一到就自动全局定位。

【前提】
  · roscore 已在跑（ros_1_core_lidar.sh 的第一步）
  · can0 已 UP（否则底盘没轮速，融合退化成纯激光，车也不会动）
  · 室内可信局域网，webui 没有认证

用法:
    python3 ~/iqr/start_all.py                  启动（已在跑的跳过）
    python3 ~/iqr/start_all.py status           只看状态，不动任何进程
    python3 ~/iqr/start_all.py stop             停掉这 4 个节点
    python3 ~/iqr/start_all.py restart          4 个全部重启
    python3 ~/iqr/start_all.py --port 8088 --name loop2
    python3 ~/iqr/start_all.py --no-fuse        不启用融合（rf2o 自己发 TF 时用）

看日志:
    tmux attach -t loc        # filt / fuse / ui 同理；Ctrl+B 再按 D 退出来
"""

import argparse
import os
import re
import signal
import socket
import subprocess
import sys
import time

IQR = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser('~')
PY = sys.executable or 'python3'

# ---------------------------------------------------------------- 小工具

def sh(cmd, timeout=15):
    """跑一条外部命令，返回 (rc, out, err)；超时当失败。"""
    try:
        p = subprocess.run(cmd, shell=True, capture_output=True, text=True,
                           timeout=timeout)
        return p.returncode, p.stdout.strip(), p.stderr.strip()
    except subprocess.TimeoutExpired:
        return 124, '', 'timeout'
    except Exception as e:
        return 1, '', str(e)


def say(tag, msg, ok=None):
    mark = '' if ok is None else ('  OK  ' if ok else '  !!  ')
    print('%-6s %s' % (mark or '[..]', msg), flush=True)


def sq(s):
    """shell 单引号转义。"""
    return "'" + s.replace("'", "'\\''") + "'"


# tmux 新建会话继承的是 tmux **server** 的环境，不是当前 shell 的。
# 所以即使启动脚本 source 过 ROS，python3 也会 import rospy 失败、立刻退出
# —— 实测就是这样，四个节点全都秒退。这里把需要的变量显式塞进命令行，
# 用 env 前缀传，不依赖任何 ros 命令。
ENV_KEEP = ('PATH', 'TERM', 'DISPLAY', 'HOME', 'USER', 'LANG', 'LC_ALL',
            'PYTHONPATH', 'PYTHONNOUSERSITE', 'LD_LIBRARY_PATH',
            'CMAKE_PREFIX_PATH', 'PKG_CONFIG_PATH', 'XDG_RUNTIME_DIR')


def env_prefix():
    parts = []
    for k in ENV_KEEP:
        v = os.environ.get(k)
        if v:
            parts.append('%s=%s' % (k, sq(v)))
    for k, v in os.environ.items():
        if k.startswith('ROS_') and v:
            parts.append('%s=%s' % (k, sq(v)))
    return ('env ' + ' '.join(parts)) if parts else ''


def tmux_has(sess):
    rc, _, _ = sh('tmux has-session -t %s 2>/dev/null' % sess)
    return rc == 0


def tmux_start(sess, cmd):
    """开一个脱离终端的 tmux 会话跑 cmd。

    末尾拼了 `echo ---- exit=$?; sleep 30`：节点要是秒退，会话不会立刻消失，
    还能把报错抓出来给人看（否则只剩一句"没起来"，什么线索都没有）。
    """
    sh('tmux kill-session -t %s 2>/dev/null' % sess)
    inner = '%s %s; echo "---- exit=$?"; sleep 30' % (env_prefix(), cmd)
    rc, _, err = sh('tmux new-session -d -s %s -c %s %s'
                    % (sess, sq(IQR), sq(inner)))
    if rc != 0:
        say(None, 'tmux 开会话失败：%s' % (err or '未知'), False)
    return rc == 0


def tmux_tail(sess, lines=6):
    _, out, _ = sh('tmux capture-pane -pt %s -S -%d 2>/dev/null'
                   % (sess, lines * 10))
    if not out:
        return ''
    keep = [x for x in out.splitlines() if x.strip()]
    return '\n'.join(keep[-lines:])


def procs_matching(pattern):
    """pgrep 拿到 [(pid, 完整命令行)]。"""
    rc, out, _ = sh("pgrep -f '%s'" % pattern)
    if rc != 0 or not out:
        return []
    res = []
    for x in out.split():
        if not x.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % x, 'rb') as f:
                cmd = f.read().decode('utf-8', 'replace').replace('\x00', ' ').strip()
        except Exception:
            continue
        res.append((int(x), cmd))
    return res


def pids_of(pattern):
    """只算 python 本体，不算 tmux 外面裹的那层 sh —— 否则节点秒退时那层
    sleep 30 还活着，会被当成"进程在"。

    不能拿 sys.executable 比字符串：从装了 miniconda 的终端里跑是
    /home/agilex/miniconda3/envs/aloha/bin/python3，从 ssh 里跑是
    /usr/bin/python3，两边互相看不见对方起的节点（实测踩过）。
    这里只要求"第一个词的可执行名以 python 开头"。
    """
    out = []
    for p, c in procs_matching(pattern):
        exe = c.split(' ', 1)[0]
        if os.path.basename(exe).startswith('python'):
            out.append(p)
    return out


def kill_pattern(pattern, wait=2.0):
    pids = [p for p, _c in procs_matching(pattern)]
    if not pids:
        return 0
    for p in pids:
        try:
            os.kill(p, signal.SIGTERM)
        except Exception:
            pass
    t0 = time.time()
    while time.time() - t0 < wait:
        alive = [p for p in pids if os.path.exists('/proc/%d' % p)]
        if not alive:
            return len(pids)
        time.sleep(0.2)
    for p in pids:
        try:
            os.kill(p, signal.SIGKILL)
        except Exception:
            pass
    return len(pids)


def can_state():
    """返回 (是否UP, 描述)。纯 ip 命令，不碰 ROS。"""
    rc, out, err = sh('ip -details link show can0 2>/dev/null')
    txt = out + err
    if not txt.strip():
        return False, 'can0 不存在（USB-CAN 没插 / 驱动没加载）'
    up = bool(re.search(r'state\s+UP', txt))
    m = re.search(r'bitrate\s+(\d+)', txt)
    br = m.group(1) if m else '?'
    return up, ('can0 UP, %s bps' % br) if up else 'can0 DOWN（未 up）'


def master_port():
    """从 ROS_MASTER_URI 里抠出主机和端口，默认 localhost:11311。"""
    uri = os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')
    m = re.match(r'https?://([^:/]+):(\d+)', uri)
    if not m:
        return '127.0.0.1', 11311
    host = m.group(1)
    if host in ('localhost', '0.0.0.0'):
        host = '127.0.0.1'
    return host, int(m.group(2))


def master_up():
    host, port = master_port()
    s = socket.socket()
    s.settimeout(0.8)
    try:
        s.connect((host, port))
        return True
    except Exception:
        return False
    finally:
        s.close()


def local_ip():
    """取本机对外 IP（给网页地址用）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('8.8.8.8', 80))
        return s.getsockname()[0]
    except Exception:
        return '127.0.0.1'
    finally:
        s.close()


def port_listening(port, host='127.0.0.1'):
    s = socket.socket()
    s.settimeout(0.5)
    try:
        s.connect((host, port))
        return True
    except Exception:
        return False
    finally:
        s.close()


def wait_port(port, timeout=12.0):
    """webui 先在 master 注册、再 bind 端口，中间差几百毫秒。等它绑上再报状态，
    否则会误报"端口没在听"。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if port_listening(port):
            return True
        time.sleep(0.3)
    return False


def ros_graph():
    """用 master 的 XMLRPC API 拿节点表（python 调用，不是 rosnode 命令）。
    返回 (nodes, pubs, subs) 三个字典；master 不在时返回 None。"""
    try:
        import rosgraph
        mgr = rosgraph.Master('/iqr_start_all_check')
        pubs, subs, _srvs = mgr.getSystemState()
    except Exception:
        return None
    nodes, pub_map, sub_map = set(), {}, {}
    for topic, who in pubs:
        pub_map.setdefault(topic, set()).update(who)
        nodes.update(who)
    for topic, who in subs:
        sub_map.setdefault(topic, set()).update(who)
        nodes.update(who)
    return nodes, pub_map, sub_map


# ---------------------------------------------------------------- 节点表

def build_nodes(args):
    """按顺序给出要起的节点。wait 是"起来后等几秒再起下一个"。"""
    ui_cmd = '%s %s/webui.py --port %d --name %s' % (
        PY, IQR, args.port, args.name)
    nodes = [
        dict(sess='filt', node='/scan_median_filter', label='激光中值滤波',
             cmd='%s %s/scan_median_filter.py _window:=3' % (PY, IQR),
             pat='scan_median_filter[.]py', wait=10),
    ]
    if not args.no_fuse:
        nodes.append(
            dict(sess='fuse', node='/odom_fusion', label='odom 融合',
                 cmd='%s %s/odom_fusion.py' % (PY, IQR),
                 pat='odom_fusion[.]py', wait=8))
    if getattr(args, 'map_mode', False):
        # 建图模式：只要滤波 + 融合。
        # scan_loc 绝对不能起 —— 它和 gmapping 都发 map->odom，
        # 两个发布者会让地图坐标系每帧跳一次，建出来的图是歪的。
        # 网页也不用（建图靠遥控/rviz，没有点位可标）。
        return nodes
    nodes += [
        dict(sess='loc', node='/scan_loc', label='定位 scan_loc',
             cmd='%s %s/scan_loc.py' % (PY, IQR),
             pat='scan_loc[.]py', wait=12),
        dict(sess='ui', node='/webui', label='网页控制台',
             cmd=ui_cmd, pat='iqr/webui[.]py', wait=6, port=args.port),
    ]
    return nodes


# ---------------------------------------------------------------- 动作

def preflight(args, fatal=False):
    print('=== 环境自检 ===')
    ok_all = True

    if not os.path.isdir(IQR):
        say(None, '找不到脚本目录 %s' % IQR, False)
        return False

    rc, _, _ = sh('command -v tmux >/dev/null 2>&1')
    say(None, 'tmux：%s' % ('有' if rc == 0 else '没有（apt install tmux）'), rc == 0)
    ok_all &= rc == 0

    try:
        import rospy  # noqa: F401
        say(None, 'rospy：可导入', True)
    except Exception as e:
        say(None, 'rospy 导不进来：%s' % e, False)
        say(None, '  说明当前 shell 没 source ROS 环境，用 ./start_all.sh 启动', None)
        ok_all = False

    up, desc = can_state()
    say(None, desc, up)
    if not up:
        print('       修：sudo bash ~/iqr/can_setup_once.sh   （只需一次密码）')
        print('       不修的后果：底盘没轮速、车不动，融合退化纯激光')
        ok_all = False

    mup = master_up()
    host, port = master_port()
    say(None, 'rosmaster %s:%d：%s' % (host, port, '在' if mup else '不在'),
        mup)
    if not mup:
        print('       先跑 ROS 那一半：  bash ~/iqr/ros_1_core_lidar.sh')
        ok_all = False

    return ok_all


def start_one(n, force=False):
    """起一个节点，已注册就跳过。返回 True=在跑。"""
    g = ros_graph()
    alive_node = g is not None and n['node'] in g[0]
    running_proc = bool(pids_of(n['pat']))
    # 只有"进程真的在"才算已运行。master 里的注册是懒清理的，节点死了
    # 名字还挂在那儿 —— 拿它当依据就会跳过启动，然后永远起不来。
    if running_proc and not force:
        say(None, '%-14s 已运行（会话 %s）' % (n['label'], n['sess']), True)
        return True
    if alive_node and not running_proc:
        say(None, '%-14s master 里还有残留注册，进程其实没了 —— 重起'
            % n['label'], None)

    # 网页端口被别人占着时，起起来会立刻 EADDRINUSE 退出，先把话说明白
    port = n.get('port')
    if port:
        for _ in range(6):
            if not port_listening(port):
                break
            time.sleep(0.5)
        if port_listening(port):
            say(None, '%-14s 端口 %d 被占用（多半是没退干净的旧 webui）'
                % (n['label'], port), False)
            print('      先收干净：bash ~/iqr/start_all.sh stop   再重启')
            return False

    before = set(pids_of(n['pat']))      # 必须在起之前记，否则"新进程"恒为空
    tmux_start(n['sess'], n['cmd'])
    t0 = time.time()
    time.sleep(1.0)      # 先等 1s：import 失败这类是秒退，太快判断容易误报成功
    while time.time() - t0 < n['wait']:
        g = ros_graph()
        fresh = set(pids_of(n['pat'])) - before
        # 必须同时满足：进程是新起的 + 已在 master 注册。只看注册会被上一轮
        # 残留的注册骗过去（master 清理是懒的），只看进程会被外层 sh 骗过去。
        if fresh and g is not None and n['node'] in g[0]:
            say(None, '%-14s 启动完成（%.1fs）' % (n['label'], time.time() - t0),
                True)
            return True
        time.sleep(0.5)
    # 到点还没好：分三种情况报，别只说"没起来"
    fresh = set(pids_of(n['pat'])) - before
    g = ros_graph()
    reg = g is not None and n['node'] in g[0]
    if fresh and reg:
        say(None, '%-14s 在跑（注册耗时长，正常）' % n['label'], True)
        return True
    say(None, '%-14s 没起来！' % n['label'], False)
    tail = tmux_tail(n['sess'], 8)
    if tail:
        print('      ---- tmux %s 的输出 ----' % n['sess'])
        for line in tail.splitlines():
            print('      ' + line)
        print('      ------------------------')
    sh('tmux kill-session -t %s 2>/dev/null' % n['sess'])
    return False


def stop_all(nodes):
    print('=== 停止 python 侧节点 ===')
    for n in reversed(nodes):
        had = tmux_has(n['sess'])
        sh('tmux kill-session -t %s 2>/dev/null' % n['sess'])
        k = kill_pattern(n['pat'])
        if had or k:
            say(None, '%-14s 已停（会话%s，进程 %d 个）'
                % (n['label'], '有' if had else '无', k), True)
        else:
            say(None, '%-14s 本来就没在跑' % n['label'], None)
    print('\nROS 那一半（roscore/雷达/导航/底盘）没动，要停用 ./robot_down.sh')


def status(nodes, args):
    print('=== tmux 会话 ===')
    _, out, _ = sh('tmux ls 2>/dev/null')
    print('  ' + (out.replace('\n', '\n  ') if out else '(无)'))

    print('\n=== CAN 总线 ===')
    up, desc = can_state()
    print('  %s  %s' % ('[OK]' if up else '[!!]', desc))

    print('\n=== 本脚本管的 %d 个节点 ===' % len(nodes))
    g = ros_graph()
    for n in nodes:
        reg = g is not None and n['node'] in g[0]
        proc = bool(pids_of(n['pat']))
        sess = tmux_has(n['sess'])
        line = []
        line.append('节点已注册' if reg else '节点没注册')
        line.append('进程在' if proc else '无进程')
        line.append('tmux %s' % ('在' if sess else '无'))
        print('  %s %-14s %s'
              % ('[OK]' if reg and proc else '[!!]', n['label'], '，'.join(line)))

    print('\n=== ROS 那一半（不归本脚本管）===')
    if g is None:
        print('  [!!] master 连不上，下面都查不了')
    else:
        nodes_set, pubs, _subs = g
        if getattr(args, 'map_mode', False):
            # 建图模式：这几项才是关键，move_base/map_server 本来就不该有
            checks = [
                ('雷达驱动', '/livox_lidar_publisher2' in nodes_set),
                ('投影 to scan', '/pointcloud_to_laserscan' in nodes_set),
                ('rf2o', '/rf2o_laser_odometry' in nodes_set),
                ('底盘 ranger_base', '/ranger_base_node' in nodes_set),
                ('gmapping', '/slam_gmapping' in nodes_set),
                ('rviz（可选）', '/rviz_map' in nodes_set or '/rviz' in nodes_set),
            ]
        else:
            checks = [
                ('雷达驱动', '/livox_lidar_publisher2' in nodes_set),
                ('投影 to scan', '/pointcloud_to_laserscan' in nodes_set),
                ('rf2o', '/rf2o_laser_odometry' in nodes_set),
                ('地图 map_server', '/map_server' in nodes_set),
                ('导航 move_base', '/move_base' in nodes_set),
                ('底盘 ranger_base', '/ranger_base_node' in nodes_set),
                ('rviz（可选）', '/rviz' in nodes_set),
            ]
        for name, ok in checks:
            print('  %s %-16s %s' % ('[OK]' if ok else '[!!]', name,
                                     '在' if ok else '没有'))
        # /scan_filtered 有没有人发
        sf = pubs.get('/scan_filtered', set())
        print('  %s /scan_filtered    发布者 %s'
              % ('[OK]' if sf else '[!!]', ','.join(sorted(sf)) or '无'))
        mp = pubs.get('/map', set())
        print('  %s /map               发布者 %s'
              % ('[OK]' if mp else '[!!]', ','.join(sorted(mp)) or '无'))
        tfp = pubs.get('/tf', set())
        if getattr(args, 'map_mode', False):
            # 建图时唯一的死敌：任何别的节点发 map->odom
            for bad in ('/scan_loc', '/amcl'):
                if bad in tfp:
                    print('  [!!] %s 正在发 /tf —— 建图前必须停掉它'
                          '（它和 gmapping 抢 map->odom），'
                          '否则地图会歪。tmux kill-session -t loc' % bad)
        else:
            if '/amcl' in nodes_set:
                print('  [!!] 检测到 /amcl 还在跑 —— 它和 scan_loc 都发 map->odom，'
                      '会互相打架，先关掉 amcl')
            print('  %s scan_loc 发 /tf     %s'
                  % ('[OK]' if '/scan_loc' in tfp else '[!!]',
                     '是（map->odom 由它出）' if '/scan_loc' in tfp else '不是'))

    print('\n=== 网页控制台 ===')
    if port_listening(args.port):
        print('  [OK] http://%s:%d' % (local_ip(), args.port))
    else:
        print('  [!!] 端口 %d 没在听' % args.port)

    # 结论
    print('\n=== 结论 ===')
    if g is None:
        print('  master 不在：bash ~/iqr/ros_1_core_lidar.sh')
        return
    nodes_set, pubs, _subs = g
    if getattr(args, 'map_mode', False):
        if '/slam_gmapping' not in nodes_set:
            print('  gmapping 还没起：bash ~/iqr/ros_3_map.sh')
        elif '/scan_loc' in pubs.get('/tf', set()):
            print('  scan_loc 还在发 map->odom，先 tmux kill-session -t loc 再重跑')
        elif not pubs.get('/scan_filtered'):
            print('  没人发 /scan_filtered：看 tmux attach -t filt')
        else:
            print('  建图链路就绪。rviz 里看地图长了没有，走完用:')
            print('    bash ~/iqr/save_map.sh [名字]      # 默认覆盖 test')
        return
    miss = [k for k, v in [('filt', '/scan_median_filter' in nodes_set),
                           ('loc', '/scan_loc' in nodes_set)] if not v]
    if '/map_server' not in nodes_set:
        print('  地图还没上：bash ~/iqr/ros_2_nav.sh（loc 会自己等 /map）')
    elif '/scan_loc' not in pubs.get('/tf', set()):
        print('  /map 有了但 scan_loc 还没发 map->odom，看 tmux attach -t loc')
    elif miss:
        print('  有节点缺：重跑 bash ~/iqr/start_all.sh')
    else:
        print('  链路完整，可以开网页标点跑任务了')


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument('action', nargs='?', default='start',
                    choices=['start', 'stop', 'restart', 'status'],
                    help='默认 start')
    ap.add_argument('--port', type=int, default=8080, help='网页端口')
    ap.add_argument('--name', default='loop1', help='任务名 mission_<name>.json')
    ap.add_argument('--no-fuse', action='store_true',
                    help='不起 odom_fusion（rf2o 自己发 TF 时用）')
    ap.add_argument('--map', dest='map_mode', action='store_true',
                    help='建图模式：只起 滤波 + odom 融合（不起 scan_loc / 网页）')
    ap.add_argument('--force', action='store_true', help='已在跑也重启')
    args = ap.parse_args()

    nodes = build_nodes(args)

    if args.action == 'status':
        status(nodes, args)
        return 0

    if args.action == 'stop':
        stop_all(nodes)
        return 0

    if args.action == 'restart':
        stop_all(nodes)
        print()
        time.sleep(1.5)
        args.force = True

    print('=== 启动 python 侧（不含任何 ros* 命令）===')
    ok = preflight(args)
    if not master_up():
        print('\n中止：rosmaster 不在，先跑 ROS 那一半。')
        print('  bash ~/iqr/ros_1_core_lidar.sh')
        return 2

    print()
    for n in nodes:
        start_one(n, force=args.force)

    wait_port(args.port, 12.0)

    print()
    status(nodes, args)

    print('\n=== 下一步 ===')
    if ros_graph() is not None and '/map_server' not in ros_graph()[0]:
        print('  1) 另开一个终端跑 ROS 那一半的第二步：')
        print('       bash ~/iqr/ros_2_nav.sh')
        print('     它起 map_server / move_base / 底盘 / rviz，约 18s。')
        print('     起来之后 /map 一到，scan_loc 会自动全局定位（约 3s）。')
        print('  2) 浏览器开 http://%s:%d' % (local_ip(), args.port))
    else:
        print('  浏览器开 http://%s:%d 标 A/B/C，然后单步执行' %
              (local_ip(), args.port))
    print('  看某个节点的日志：tmux attach -t loc   （Ctrl+B D 退出）')
    print('  急停：网页上那个红色 STOP，或 python3 ~/iqr/start_all.py stop')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
