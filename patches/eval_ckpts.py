#!/usr/bin/env python3
# 在同一批验证帧上对比多个 checkpoint 的 l1 / kl / loss，找出最值得用的那一个。
# 口径与 train.py 的 validation 完全一致（policy.eval() + 同样的归一化 + chunk 32 步 l1）。
import os
import sys
import numpy as np
import torch

DEVEL_DIR = os.path.expanduser('~/cobot_magic/aloha-devel')
ACT_DIR = os.path.join(DEVEL_DIR, 'act')
sys.path.insert(0, DEVEL_DIR)   # robomimic 是源码目录，放在 aloha-devel 下
sys.path.insert(0, ACT_DIR)     # utils / policy
os.chdir(DEVEL_DIR)

from utils import set_seed, load_data
from policy import ACTPolicy

CKPT_DIR = '/home/agilex/train_1125'
DATA_DIR = '/home/agilex/data/aloha_mobile_dummy'
CAMS = ['cam_high', 'cam_left_wrist', 'cam_right_wrist']
EPOCHS = [7000, 7200, 7400, 7600, 7900, 8000, 8400]
N_SAMPLE = 400         # 采样帧数（验证集 4 条 episode，每条取 100 帧，约占 20%）
BS = 4

policy_config = dict(
    lr=4e-5, state_dim=14, lr_backbone=4e-5, backbone='resnet18',
    masks=False, weight_decay=1e-4, dilation=False, position_embedding='sine',
    loss_function='l1', chunk_size=32, camera_names=CAMS,
    use_depth_image=False, use_robot_base=False, kl_weight=10,
    hidden_dim=512, dim_feedforward=3200, enc_layers=4, dec_layers=7,
    nheads=8, dropout=0.1, pre_norm=False,
)

print('=== 复现训练时的数据划分（set_seed(1) 后 load_data）===', flush=True)
set_seed(1)
train_dl, val_dl, stats, _ = load_data(DATA_DIR, 20, 0, False, False, CAMS, 4, 4)
val_ds = val_dl.dataset
print('val episode_ids:', list(val_ds.episode_ids), flush=True)
del train_dl

print('=== 缓存验证帧（所有 ckpt 共用同一批，保证公平）===', flush=True)
np.random.seed(2024)
items = [val_ds[i % len(val_ds)] for i in range(N_SAMPLE)]
imgs = torch.stack([it[0] for it in items])
qpos = torch.stack([it[2] for it in items])
acts = torch.stack([it[3] for it in items])
ispad = torch.stack([it[4] for it in items])
print('cached:', tuple(imgs.shape), tuple(qpos.shape), tuple(acts.shape), flush=True)
del items

results = []
for ep in EPOCHS:
    path = os.path.join(CKPT_DIR, f'policy_epoch_{ep}_seed_0.ckpt')
    if not os.path.exists(path):
        print(f'[skip] {ep} 不存在', flush=True)
        continue
    policy = ACTPolicy(policy_config)
    sd = torch.load(path, map_location='cpu')
    policy.load_state_dict(sd)
    policy.cuda().eval()
    l1s, kls, losses = [], [], []
    with torch.inference_mode():
        for i in range(0, N_SAMPLE, BS):
            d = imgs[i:i + BS].cuda()
            q = qpos[i:i + BS].cuda()
            a = acts[i:i + BS].cuda()
            ip = ispad[i:i + BS].cuda()
            fd, _ = policy(d, None, q, a, ip)
            l1s.append(fd['l1'].item())
            kls.append(fd['kl'].item())
            losses.append(fd['loss'].item())
    m_l1, s_l1, m_kl, m_loss = float(np.mean(l1s)), float(np.std(l1s)), float(np.mean(kls)), float(np.mean(losses))
    results.append((ep, m_l1, s_l1, m_kl, m_loss))
    print(f'EPOCH {ep:5d}   l1 {m_l1:.5f} +-{s_l1:.5f}   kl {m_kl:.4f}   loss {m_loss:.5f}', flush=True)
    del policy, sd
    torch.cuda.empty_cache()

print('\n=== 汇总（l1 升序）===')
for r in sorted(results, key=lambda x: x[1]):
    print(f'epoch {r[0]:5d}   l1 {r[1]:.5f}   kl {r[3]:.4f}   loss {r[4]:.5f}')
print('\n=== 汇总（loss 升序，train.py 选 best 用的就是它）===')
for r in sorted(results, key=lambda x: x[4]):
    print(f'epoch {r[0]:5d}   loss {r[4]:.5f}   l1 {r[1]:.5f}   kl {r[3]:.4f}')
