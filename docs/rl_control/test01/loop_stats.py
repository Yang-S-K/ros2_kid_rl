#!/usr/bin/env python3
"""REAL_TEST_01 用：讀 policy_node_v3 存的 v3_*.npz，算每圈花多少時間。

    python3 ~/rl_test01/loop_stats.py            # 最新的一份
    python3 ~/rl_test01/loop_stats.py a.npz ...  # 指定檔案
"""
import glob
import os
import sys

import numpy as np

ARM_MS = 3.0      # policy_node 要讀全部馬達，現在 rl_deploy 走路時不讀手臂那條（t12 實測中位 2.7 ms）
LIMIT_MS = 15.0   # PLAN 階段 0 的通過條件（99%）
STEP_MS = 20.0
MAX_RUN = 2        # 連續超過 20 ms 最多幾圈（t27 只開 RL、沒有背景程式時就有 2 圈）
# 能不能走：t26 停 88 ms、連續 20 圈 → 斜到 22°；t27 停 45 ms、連續 2 圈 → 正常
WALK_STALL_MS, WALK_RUN = 60.0, 5


def longest_run(mask):
    best = n = 0
    for m in mask:
        n = n + 1 if m else 0
        best = max(best, n)
    return best


def report(path):
    d = np.load(path, allow_pickle=True)
    names = [str(x) for x in d['tm_names']]
    tm = d['tm'][1:]                       # 第一圈的 prev_loop 屬於進 POLICY 之前
    if len(tm) < 100:
        print(f'{os.path.basename(path)}：只有 {len(tm)} 圈，太短，不算')
        return
    col = {n: tm[:, i] for i, n in enumerate(names)}
    print(f'=== {os.path.basename(path)}｜{len(tm)} 圈（{len(tm) / 50:.0f} 秒）｜load {np.median(col["load1"]):.1f}')
    for key, label in (('prev_loop', '一整圈'), ('read', '讀馬達'), ('infer', '推論'), ('write', '寫馬達'), ('gap', '兩圈間隔')):
        v = col[key][np.isfinite(col[key])]
        print(f'  {label:<5}　中位 {np.median(v):5.1f}　99% {np.percentile(v, 99):5.1f}　最大 {v.max():6.1f} ms')
    loop = col['prev_loop']
    over = loop > STEP_MS
    run, p99, stall = longest_run(over), np.percentile(loop, 99), col['gap'].max()
    print(f'  超過 {STEP_MS:.0f} ms：{over.sum()} 圈（{100 * over.mean():.2f}%），最長連續 {run} 圈')
    print(f'  加上讀手臂約 {ARM_MS:.0f} ms 後，99% 估計 {p99 + ARM_MS:.1f} ms（要 < {LIMIT_MS:.0f}）')
    ok = p99 + ARM_MS < LIMIT_MS and run <= MAX_RUN
    print(f'  迴圈時間：{"✅ 通過" if ok else "❌ 沒過"}')
    print(f'  能不能走：{"✅ 可以走" if stall < WALK_STALL_MS and run < WALK_RUN else "⛔ 先不要走"}（最久 {stall:.0f} ms 沒更新）')


files = sys.argv[1:] or sorted(glob.glob(os.path.expanduser('~/kid_v3_logs/v3_*.npz')), key=os.path.getmtime)[-1:]
if not files:
    sys.exit('❌ ~/kid_v3_logs/ 沒有 v3_*.npz（要按過 Y 再按 X 才會存）')
for f in files:
    report(f)
