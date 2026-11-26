#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""t_dry.py —— 本地验证 do_rect_round 的计划分支（不需要 ROS）。

只跑 --dry-run 那条路径：不碰 tf、不发 cmd_vel，纯看算出来的
直行/后退/横移量和日志文案对不对。
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission as M  # noqa: E402


class FakeRo(object):
    def __init__(self):
        self.msgs = []

    def _p(self, tag, fmt, a):
        s = (fmt % a) if a else fmt
        self.msgs.append('%s %s' % (tag, s))

    def loginfo(self, fmt, *a):
        self._p('[INFO]', fmt, a)

    def logwarn(self, fmt, *a):
        self._p('[WARN]', fmt, a)

    def logerr(self, fmt, *a):
        self._p('[ERR ]', fmt, a)

    def logwarn_throttle(self, _sec, fmt, *a):
        self._p('[WARN]', fmt, a)

    def sleep(self, _t):
        pass

    def is_shutdown(self):
        return False


def main():
    M.rospy = FakeRo()

    # 现场 loop1 的三个点（从话题里抓的实际坐标）
    A = (0.017, -0.152)
    B = (-1.517, -1.158)
    C = (-0.560, 1.037)

    m = M.Mission('drytest')
    m.data['axis'] = {'deg': -147.93, 'a': [0.0, 0.0], 'b': [1.0, 0.0],
                      'manual': True}
    m.data['steps'] = [{'type': 'rect_round', 'start': list(A),
                        'end': list(B), 'to': list(C)}]

    ok = True
    for use_nav in (False, True):
        print("=" * 66)
        print("use_nav = %s" % use_nav)
        print("=" * 66)
        r = M.Runner(m, dry_run=True, use_nav=use_nav)
        r.setup()
        M.rospy.msgs = []
        got = r.do_rect_round(1, m.steps[0])
        for line in M.rospy.msgs:
            print("  " + line)
        print("  -> 返回 %s" % got)
        if not got:
            ok = False
        # 关键断言：默认（use_nav=False）必须是直行，不能出现"导航"
        if not use_nav:
            joined = '\n'.join(M.rospy.msgs)
            if '导航' in joined:
                print("  !! 默认模式里出现了导航，改漏了")
                ok = False
        print("")

    print("结果：%s" % ('全部符合预期' if ok else '有问题，见上面'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
