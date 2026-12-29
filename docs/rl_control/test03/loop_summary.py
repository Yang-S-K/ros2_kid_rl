"""REAL_TEST_03 用：看 policy_node 的迴圈時間。用法：python3 loop_summary.py [loop_*.npz]（不給 = ~/rl_control_logs 最新的）"""
import glob
import os
import sys

import numpy as np

STATES = ("MOTION", "ENTER", "HOLD", "POLICY", "EXIT", "LOST")
fs = sys.argv[1:] or sorted(glob.glob(os.path.expanduser("~/rl_control_logs/loop_*.npz")), key=os.path.getmtime)[-1:]
if not fs:
    sys.exit("沒有 loop_*.npz。policy_node 要先按 Ctrl-C 關掉才會存檔")
for f in fs:
    z = np.load(f)
    c, d = [str(x) for x in z["cols"]], z["data"][100:]           # 開機前 2 秒不算
    k = {n: i for i, n in enumerate(c)}
    print(f"{f}：{len(d)} 圈（{len(d) / 50:.0f} 秒）")
    for s in range(len(STATES)):
        x = d[d[:, k["state"]] == s]
        if len(x) < 25:
            continue
        T, g = x[:, k["total"]], x[:, k["gap"]]
        over = T > 20
        run = best = 0
        for o in over:
            run = run + 1 if o else 0
            best = max(best, run)
        p99 = np.percentile(T, 99)
        ok = p99 < 15 and best < 3
        print(f"  {STATES[s]}（{len(x) / 50:.0f} 秒）{'✅' if ok else '❌'} 一整圈 中位 {np.median(T):.1f}、99% {p99:.1f}、最大 {T.max():.1f} ms"
              f"｜超過 20 ms {over.sum()} 圈、最長連續 {best}｜兩圈間隔最大 {g.max():.0f} ms")
        print("      各段中位／99%：" + "  ".join(f"{n} {np.median(x[:, k[n]]):.1f}／{np.percentile(x[:, k[n]], 99):.1f}" for n in ("read", "ctl", "write", "pub")))
