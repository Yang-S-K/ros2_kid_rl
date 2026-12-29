"""停下後會不會自己重踏、被推時還會不會踏：整套 Controller（policy_node 同一份核心）在有磁吸間隙的 MuJoCo 裡跑。

    KID_FLEX=1 ~/microduck_rl/.venv/bin/python restep_check.py stop|hands|kick|slow <seed 數> [舊的 deploy_v3_core.py]
給第三個參數就改用那份核心（新舊比較用）。KID_FLEX 沒設 = 硬結構。
"""
import importlib.util
import json
import multiprocessing as mp
import os
import sys

R = os.path.expanduser("~/ros2_kid_rl/src/rl_control")
sys.path[:0] = [R, os.path.expanduser("~/isaac_projects/kid_v2/scripts/sysid")]
if len(sys.argv) > 3:
    n = "rl_control.adapters.deploy_v3_core"
    sp = importlib.util.spec_from_file_location(n, sys.argv[3])
    sys.modules[n] = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(sys.modules[n])

import numpy as np  # noqa: E402

import flex  # noqa: E402
from rl_control.tools.sim_run import Fell, SimRobot, seed_noise  # noqa: E402

A = os.path.expanduser("~/isaac_projects/kid_v2/assets/sysid/flex_sets_1225.json")
FLEX = json.load(open(A))["sets"] if os.environ.get("KID_FLEX") == "1" else []
MOVES = {"踏步": (0, 0, 0), "前0.1": (.1, 0, 0), "前0.3": (.3, 0, 0), "左0.1": (0, .1, 0), "轉0.3": (0, 0, .3), "轉1.0": (0, 0, 1.0)}
CASES = {"stop": list(MOVES), "hands": list(MOVES), "kick": [0.5, 0.7], "slow": [6, 8]}


def run(job):
    kind, case, seed = job
    flex.patch(FLEX[seed % len(FLEX)] if FLEX else {})
    r = SimRobot(seed=seed, vin=[15.4, 14.4][seed % 2], bias_deg=1.5)
    r.c.store.request("base")
    seed_noise(r)
    r.go(1.5)
    try:
        if not r.on("base"):
            return kind, case, "開不起來：" + r.c.fail, 0, 0, 0
        core = r.c.pol.adapter.core
        if kind in ("stop", "hands"):
            if kind == "hands":                       # 兩手往前抬約 18°，跟 rl_test 一樣
                for i, dv in ((1, -200), (5, 200)):
                    r.set_upper(i, r.up[i] + dv)
                r.go(1.0)
            n = secs = 0
            for _ in range(2):
                r.walk(*MOVES[case])
                r.go(3 + 0.037 * seed)
                n0 = core.n_push
                r.c.set_walk(False)
                t = r.t
                ok = r.go(15, r.c.stable)
                secs = max(secs, r.t - t if ok else 99)
                r.go(4)
                n += core.n_push - n0
            return kind, case, "", n, secs, r.max_tilt
        r.go(3)
        n0, d, a = core.n_push, r.sim.d, 2 * np.pi * seed / 8
        u = np.array([np.cos(a), np.sin(a)])
        if kind == "kick":
            d.qvel[:2] += case * u
            r.go(6)
        else:
            d.xfrc_applied[r.sim.base, :2] = case * u
            r.go(2.5)
            d.xfrc_applied[r.sim.base, :2] = 0
            r.go(5)
        return kind, case, "", core.n_push - n0, 0, r.max_tilt
    except Fell:
        return kind, case, "倒", 0, 0, 0


if __name__ == "__main__":
    kind, seeds = sys.argv[1], int(sys.argv[2])
    with mp.Pool(int(os.environ.get("SIM_PROCS", 3))) as p:
        got = p.map(run, [(kind, c, s) for c in CASES[kind] for s in range(seeds)], chunksize=1)
    for c in CASES[kind]:
        g = [x for x in got if x[1] == c]
        ok = [x for x in g if not x[2]]
        bad = sorted({x[2] for x in g if x[2]} - {"倒"})
        s = f"{kind} {c}：{len(g)} 次，倒 {sum(x[2] == '倒' for x in g)}"
        if kind in ("stop", "hands"):
            t = [x[4] for x in ok]
            s += (f"，有重踏 {sum(x[3] > 0 for x in ok)}（共 {sum(x[3] for x in ok)} 次），站穩秒 中位 {np.median(t):.1f}、最久 "
                  f"{max(t):.1f}，超過 12 秒 {sum(v > 12 for v in t)}")
        else:
            s += f"，有踏步 {sum(x[3] > 0 for x in ok)}，最大傾角中位 {np.median([x[5] for x in ok] or [0]):.1f}"
        print(s, *bad, flush=True)
