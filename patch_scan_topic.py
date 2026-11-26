#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""让 rf2o 和 amcl 的激光输入话题可切换，默认回到原厂 /scan。

改之前的状态：
    open_lidar.launch      rf2o 的 laser_scan_topic 写死 /scan_filtered
    navigation_4wd.launch  amcl 的 scan remap 写死 /scan_filtered
后果：不跑 scan_median_filter.py 就没有 /scan_filtered，rf2o 不产 odom，
      amcl 收不到激光 —— 建图（gmapping 读 /scan 但依赖 odom）直接瘸腿。

改之后：
    open_lidar.launch      <arg name="scan_topic" default="/scan"/>
                           rf2o 读 $(arg scan_topic)
    navigation_4wd.launch  <arg name="scan_topic" default="/scan"/>
                           amcl 读 $(arg scan_topic)

于是：
    建图     roslaunch ranger_bringup open_lidar.launch        # 原厂，/scan
             roslaunch ranger_bringup gmapping.launch
    导航     roslaunch ranger_bringup open_lidar.launch scan_topic:=/scan_filtered
             python3 ~/iqr/scan_median_filter.py
             roslaunch ranger_bringup navigation_4wd.launch scan_topic:=/scan_filtered

用法：python3 patch_scan_topic.py
"""

import os
import re
import shutil
import time
import xml.etree.ElementTree as ET

LA = os.path.expanduser('~/agilex_ws/src/ranger_ros/ranger_bringup/launch')
STAMP = '.bak.' + time.strftime('%m%d%H%M')

ARG_BLOCK = (
    '\n    <!-- 激光输入话题：默认原文 /scan（建图用原厂流程）\n'
    '         导航要抗漂移就传 scan_topic:=/scan_filtered -->\n'
    '    <arg name="scan_topic" default="/scan"/>'
)

TASKS = [
    ('open_lidar.launch',
     '<param name="laser_scan_topic" value="/scan_filtered"/>',
     '<param name="laser_scan_topic" value="$(arg scan_topic)"/>'),
    ('navigation_4wd.launch',
     '<remap from="scan" to="/scan_filtered"/>',
     '<remap from="scan" to="$(arg scan_topic)"/>'),
]


def xml_ok(path):
    try:
        ET.parse(path)
        return True, ''
    except Exception as e:
        return False, str(e)


def patch(fname, old, new):
    path = os.path.join(LA, fname)
    if not os.path.exists(path):
        print('  [跳过] 文件不存在: %s' % path)
        return False

    s = open(path).read()
    was_ok = xml_ok(path)[0]

    if 'name="scan_topic"' not in s:
        # 只插一次，放在第一个 <launch> 之后
        s2 = re.sub(r'(<launch[^>]*>)', r'\1' + ARG_BLOCK, s, count=1)
        if s2 == s:
            print('  [失败] 找不到 <launch> 标签')
            return False
        s = s2

    if old not in s:
        print('  [失败] 找不到目标串: %s' % old)
        print('         可能已经改过了，当前内容里搜一下:')
        for i, line in enumerate(s.splitlines(), 1):
            if 'laser_scan_topic' in line or 'remap' in line:
                print('         %d: %s' % (i, line.strip()[:80]))
        return False

    s = s.replace(old, new)
    shutil.copy2(path, path + STAMP)
    with open(path, 'w') as f:
        f.write(s)

    ok, err = xml_ok(path)
    if was_ok and not ok:
        shutil.copy2(path + STAMP, path)
        print('  [回滚] 改完 XML 解析失败: %s' % err)
        return False
    print('  [OK] %s  (备份 %s%s)' % (fname, fname, STAMP))
    return True


def main():
    print('目标目录: %s' % LA)
    print('')
    done = 0
    for fname, old, new in TASKS:
        if patch(fname, old, new):
            done += 1
    print('')
    print('完成 %d/%d' % (done, len(TASKS)))
    print('')
    for fname, _, _ in TASKS:
        path = os.path.join(LA, fname)
        if not os.path.exists(path):
            continue
        for line in open(path):
            t = line.strip()
            if 'scan_topic' in t or 'laser_scan_topic' in t or 'remap from="scan"' in t:
                print('  %-22s %s' % (fname, t[:90]))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
