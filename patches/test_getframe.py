#!/usr/bin/env python3
"""只读验证 get_frame()：不加载模型、不发布指令、不动手臂"""
import sys, os, time
sys.path.insert(0, os.path.expanduser('~/cobot_magic/aloha-devel'))
sys.path.insert(0, os.path.expanduser('~/cobot_magic/aloha-devel/act'))

import numpy as np
import inference as inf

sys.argv = ['test_getframe', '--ckpt_dir', '/home/agilex/train_1125',
            '--ckpt_name', 'policy_epoch_7600_seed_0.ckpt']
args = inf.get_arguments()
op = inf.RosOperator(args)

print('节点已起，等 3 秒攒数据...', flush=True)
time.sleep(3)

N = 120
ok = 0
fails = 0
lat = []
frame_shapes = None
t0 = time.time()
for i in range(N):
    a = time.time()
    r = op.get_frame()
    b = time.time()
    if r:
        ok += 1
        lat.append(b - a)
        if frame_shapes is None:
            frame_shapes = [getattr(x, 'shape', None) for x in r[:3]]
    else:
        fails += 1
    time.sleep(max(0, 0.025 - (b - a)))     # 模拟 40Hz 控制频率

el = time.time() - t0
print('---- 结果 ----')
print('调用 %d 次, 成功 %d, 失败 %d, 成功率 %.1f%%' % (N, ok, fails, 100.0 * ok / N))
print('实际循环频率 %.1f Hz (目标 40Hz)' % (N / el))
if lat:
    print('get_frame 平均耗时 %.2f ms, 最大 %.2f ms' % (1000 * np.mean(lat), 1000 * np.max(lat)))
print('三路图像 shape:', frame_shapes)
