#!/usr/bin/env python3
"""實機紀錄離線重算：每次停下站住後，舊／新重踏規則各會不會觸發（只看站住的那段，開迴路）。

    python3 restep_replay.py <records 資料夾>
舊 = 12-29 以前（寬限 0.5 s、門檻 2.5°、平常站姿從 0 起算），新 = deploy_v3_core.py 現在的。
"""
import glob
import sys
from pathlib import Path

import numpy as np

ROOT = Path.home() / "ros2_kid_rl/src"
sys.path.insert(0, str(ROOT / "rl_control"))
from rl_control import loader  # noqa: E402

DT = 0.02


def fires(lean, rate, tilt, wxy, old):
    avg, t = np.zeros(2), 0.0
    for i in range(len(tilt)):
        t += DT
        settled = old or t > 1.0 + 1e-9
        dev = float(np.linalg.norm(lean[i] - avg + 0.15 * rate[i]))
        avg = np.clip(avg + (lean[i] - avg) * DT / (3.0 if settled else t), -2.5, 2.5)
        if t > 0.5 and (tilt[i] > 5.0 or wxy[i] > 0.5 or (settled and dev > (2.5 if old else 3.5))):
            return round(t, 2)
    return None


def main(folder, core):
    n, res = 0, [0, 0]
    for f in sorted(glob.glob(folder + "/v3_*.npz")):
        d = np.load(f, allow_pickle=True)
        if str(d["policy"]) != "base":
            continue
        g = np.array([core.gravity(q) for q in d["quat"]])
        w = d["gyr"] @ core.imu_rot.T
        lean = np.degrees(np.c_[core.g_ref[1] - g[:, 1], g[:, 0] - core.g_ref[0]])
        tilt = np.degrees(np.arccos(np.clip(g @ core.g_ref, -1, 1)))
        print(Path(f).name, "傾角跟紀錄最多差", round(float(np.abs(tilt - d["tilt"]).max()), 2))
        want, mode, walked, i = d["want"], d["mode"], False, 0
        while i < len(want):
            if want[i] != 0:
                walked = True
            if walked and want[i] == 0 and mode[i] == 0:
                j = i
                while j < len(want) and want[j] == 0 and mode[j] == 0:
                    j += 1
                if (j - i) * DT > 0.5:
                    r = [fires(lean[i:j], w[i:j, :2], tilt[i:j], np.radians(np.linalg.norm(w[i:j, :2], axis=1)), o) for o in (True, False)]
                    n += 1
                    res = [res[k] + (r[k] is not None) for k in (0, 1)]
                    print(f"  站住 {(j - i) * DT:5.1f} s  舊規則觸發 {r[0]}  新規則觸發 {r[1]}")
                walked, i = False, j
            else:
                i += 1
    print(f"共 {n} 次站住，會重踏：舊 {res[0]}、新 {res[1]}")


if __name__ == "__main__":
    p = loader.load("base")
    a = getattr(p, "adapter", p)
    main(sys.argv[1], next(v for v in [a, *vars(a).values()] if hasattr(v, "g_ref")))
