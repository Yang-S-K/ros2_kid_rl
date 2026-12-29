"""階段 1 的 MuJoCo 測試：每格 16 次（零點 ±1.5°、15.4／14.4 V 交替、觀測雜訊開），印出倒幾次。

    cd ~/ros2_kid_rl/src/rl_control
    systemd-run --user --scope -q -p MemoryMax=4G ~/microduck_rl/.venv/bin/python -m rl_control.tools.sim_suite 名稱 [名稱…]
名稱可以加「:起-迄」只跑其中幾格（例 ramp:0-3），每次約一分鐘。名稱：ramp speed random arms armswalk heading switch faults stop（不給 = 列出來）
"""

from __future__ import annotations

import multiprocessing as mp
import os
import resource
import sys
import time

import numpy as np

from .sim_run import DT, S, Fell, SimRobot, seed_noise
from ..state_machine import Config

N, PROCS = 16, int(os.environ.get("SIM_PROCS", 6))
ARMS = {"雙手前伸": {"LshouderJoint": -1.57, "RshouderJoint": 1.57}, "左手前伸": {"LshouderJoint": -1.57}}


def robot(seed, cfg=None, soft=False, bias=1.5):
    r = SimRobot(seed=seed, vin=[15.4, 14.4][seed % 2], bias_deg=bias, cfg=cfg or Config())
    for n in ("base", "t_test"):
        r.c.store.request(n)
    seed_noise(r)
    if soft:
        r.sim.m.geom_solref[r.sim.floor] = [0.03, 1.0]
        r.sim.m.geom_priority[r.sim.floor] = 1
    r.strict = True                          # 不該停的時候停掉，算「流程不對」
    r.go(1.5)
    return r


def need(ok, r, what):
    if not ok:
        raise RuntimeError(f"{what}：{r.c.fail or r.c.state}")


# ── 各種情況。回傳要平均的數字；倒了丟 Fell，流程不對丟 RuntimeError ─────────────
def ramp(seed, name, sec, soft):
    r = robot(seed, Config(enter_ramp_s=sec, exit_ramp_s=sec), soft)
    for _ in range(3):
        need(r.on(name), r, "進場")
        r.go(0.6)
        need(r.off(), r, "退場")
        r.go(0.5)
    return dict(最大傾角=r.max_tilt)


JUMPS = {"0→前0.3": ((0, 0, 0), (.3, 0, 0)), "前0.3→後0.2": ((.3, 0, 0), (-.2, 0, 0)), "左0.1→右0.1": ((0, .1, 0), (0, -.1, 0)),
         "前0.3→加轉0.47": ((.3, 0, 0), (.3, 0, .47)), "原地+1.1→-1.1": ((0, 0, 1.1), (0, 0, -1.1)),
         "原地1.1→前0.3": ((0, 0, 1.1), (.3, 0, 0)), "前0.3→原地-1.1": ((.3, 0, 0), (0, 0, -1.1))}


def speed(seed, name, jump):
    r = robot(seed)
    need(r.on(name), r, "進場")
    a, b = JUMPS[jump]
    for v in (a, b, a, b):
        r.walk(*v)
        r.go(3)
    r.c.set_walk(False)
    need(r.go(6, r.c.stable), r, "停不穩")
    return dict(最大傾角=r.max_tilt)


def random(seed, name):
    """60 秒隨便下指令：速度亂跳（會超出範圍）、突然停、關掉再開、換 policy。"""
    r = robot(seed)
    g = np.random.default_rng(1000 + seed)
    need(r.on(name), r, "進場")
    n = 0
    while r.t < 65:
        u = g.random()
        if u < 0.75:
            v = g.uniform((-.4, -.15, -1.3), (.5, .15, 1.3)) * (g.random(3) < 0.6)
            r.walk(*v)
        elif u < 0.88:
            r.c.set_walk(False)
        elif u < 0.94:
            r.c.policy_off()
            r.go(g.uniform(0.02, 8))
            need(r.on(name), r, "再開")
        else:
            name = "t_test" if name == "base" else "base"
            need(r.on(name), r, "換 policy")
        n += 1
        r.go(g.uniform(0.1, 2.0))
    need(r.off(), r, "退場")
    return dict(最大傾角=r.max_tilt, 指令數=n)


def arms(seed, name, arm, sec):
    """站著動手：sec 秒伸出去、停 2 秒、收回來。"""
    r = robot(seed)
    need(r.on(name), r, "進場")
    core, base = r.c.pol.adapter.core, r.sim.up_def.copy()
    tgt = base.copy()
    for k, v in ARMS[arm].items():
        tgt[S.UPPER.index(k)] = v
    t0, n0 = r.t + 1, core.n_push

    def move(q):
        t = q.t - t0
        q.sim.up_def = base + (tgt - base) * (np.clip(t / sec, 0, 1) - np.clip((t - sec - 2) / sec, 0, 1))
    r.go(4 + 2 * sec, each=move)
    need(r.go(6, r.c.stable), r, "停不穩")
    return dict(最大傾角=r.max_tilt, 誤踏步=core.n_push - n0)


def armswalk(seed, name, arm, which, **off):
    """手先花 1.5 秒移到位，再走一個方向、停下。倒的話看是手到位時、走路中，還是停下時。"""
    r = robot(seed)
    for k, v in off.items():
        setattr(r.c.store.loaded[name].adapter.core, k, v)
    need(r.on(name), r, "進場")
    base = r.sim.up_def.copy()
    tgt, t0 = base.copy(), r.t
    for k, v in ARMS.get(arm, {}).items():
        tgt[S.UPPER.index(k)] = v

    def move(q):
        q.sim.up_def = base + (tgt - base) * min((q.t - t0) / 1.5, 1.0)
    r.go(2.5, each=move)
    out = {}
    for lab, v in ((which, {"前0.2": (.2, 0, 0), "左0.1": (0, .1, 0), "右0.1": (0, -.1, 0), "轉1.0": (0, 0, 1.0)}[which]),):
        r.walk(*v)
        r.go(1.5)
        p, y, th = r.sim.d.qpos[:2].copy(), r.yaw, 0.0
        fwd = side = 0.0
        for _ in range(int(3 / DT)):
            r.go(DT)
            q, y1 = r.sim.d.qpos[:2].copy(), r.yaw
            d = q - p
            fwd += d[0] * np.cos(y) + d[1] * np.sin(y)
            side += -d[0] * np.sin(y) + d[1] * np.cos(y)
            th += (y1 - y + np.pi) % (2 * np.pi) - np.pi
            p, y = q, y1
        out[lab] = {"前0.2": fwd, "左0.1": side, "右0.1": -side, "轉1.0": th}[lab] / 3
        r.c.set_walk(False)
        need(r.go(6, r.c.stable), r, "停不穩")
    return out


def heading(seed, fix, drift):
    """站著時陀螺以為轉了 drift 度（漂移或被人轉動），再往前走 6 秒：機器人自己轉了幾度。"""
    r = robot(seed)
    core = r.c.store.loaded["base"].adapter.core
    core.hold_restart, core.hold_err_max = fix, np.radians(12) if fix else 0.0
    need(r.on("base"), r, "進場")
    r.gyro_add[2] = -drift / 2.0                     # 感測器 z 朝下
    r.go(2)
    r.gyro_add[2] = 0
    y0 = r.yaw
    r.walk(0.2)
    r.go(6)
    d = np.degrees((r.yaw - y0 + np.pi) % (2 * np.pi) - np.pi)
    return dict(自己轉=d, 轉的絕對值=abs(d))


def turnstop(seed, fix):
    """原地轉 1.1 三秒，然後旋轉送 0、繼續踏：又多轉了幾度。"""
    r = robot(seed)
    core = r.c.store.loaded["base"].adapter.core
    core.hold_restart, core.hold_err_max = fix, np.radians(12) if fix else 0.0
    need(r.on("base"), r, "進場")
    r.walk(0, 0, 1.1)
    turned, y = 0.0, r.yaw
    for _ in range(int(6 / DT)):
        r.go(DT)
        turned += (r.yaw - y + np.pi) % (2 * np.pi) - np.pi
        y = r.yaw
    r.walk(0, 0, 0)
    r.go(1.0)
    y0 = r.yaw
    r.go(6)
    return dict(轉6秒=np.degrees(turned), 送0一秒後又轉=np.degrees((r.yaw - y0 + np.pi) % (2 * np.pi) - np.pi))


def switch(seed, a, b, v):
    r = robot(seed)
    need(r.on(a), r, "進場")
    T = []
    for n in (b, a, b):
        r.walk(*v)
        r.go(3)
        t = r.t
        need(r.on(n), r, "換 policy")
        T.append(r.t - t)
    need(r.off(), r, "退場")
    return dict(最大傾角=r.max_tilt, 換一次秒=np.mean(T))


def faults(seed, what, v, plant=0.0):
    """走路中出事 → policy 自動停、腿慢慢回 stand。這裡的「倒」是看停掉之後有沒有自己站住。"""
    r = robot(seed, Config(fault_plant_s=plant))
    need(r.on("base"), r, "進場")
    r.walk(*v)
    r.go(2 + 0.037 * seed)
    r.strict = False
    if what == "IMU 斷":
        r.imu_ok = False
    elif what == "馬達斷0.5秒":
        r.motor_ok = False
        r.go(0.5)
        r.motor_ok = True
    elif what == "轉接程式出錯":
        r.c.pol.adapter.step = lambda s, c: 1 / 0
    elif what == "讀值卡住":
        r.freeze = True
        r.go(0.3)
        r.freeze = False
    ok = r.go(8, lambda: r.c.state == "MOTION")
    need(ok and r.c.fail, r, "沒有停掉")
    r.go(1)
    return dict(最大傾角=r.max_tilt)


def long(seed, name):
    """站 5 分鐘（陀螺每分鐘漂 4°）再往前走 6 秒。"""
    r = robot(seed)
    need(r.on(name), r, "進場")
    core = r.c.pol.adapter.core
    r.gyro_add[2] = -4 / 60
    y0 = r.yaw
    r.go(300)
    y1, n = r.yaw, core.n_push
    r.walk(0.2)
    r.go(6)
    r.c.set_walk(False)
    need(r.go(6, r.c.stable), r, "停不穩")
    f = lambda a: (np.degrees(a) + 180) % 360 - 180   # noqa: E731
    return dict(站著轉了=f(y1 - y0), 走路時轉了=f(r.yaw - y1), 踏步次數=n, 最大傾角=r.max_tilt)


def armspatch(seed, off, which):
    """雙手前伸走路會倒：是哪個補償造成的？"""
    return armswalk(seed, "base", "雙手前伸", which, **{k: False for k in off.split("+") if k})


def stop(seed, name, soft, v):
    """從走路停到站穩要幾秒。soft = 停之前先照變化限制減速。"""
    r = robot(seed)
    r.c.cmd.soft_stop = soft
    need(r.on(name), r, "進場")
    r.walk(*v)
    r.go(4 + 0.037 * seed)
    p, t = r.sim.d.qpos[:2].copy(), r.t
    r.c.set_walk(False)
    need(r.go(6, r.c.stable), r, "停不穩")
    sec, dist = r.t - t, float(np.linalg.norm(r.sim.d.qpos[:2] - p))
    r.go(3)
    return dict(站穩秒=sec, 停下前又走cm=dist * 100, 最大傾角=r.max_tilt)


CASES = {
    "ramp": (ramp, [(n, s, False) for n in ("base", "t_test") for s in (3, 2, 1.5, 1, .7, .4)] + [(n, s, True) for n in ("base", "t_test") for s in (3, 1.5, 1)]),
    "speed": (speed, [(n, j) for n in ("base", "t_test") for j in JUMPS]),
    "random": (random, [("base",), ("t_test",)]),
    "arms": (arms, [(n, a, s) for n in ("base",) for a in ARMS for s in (.3, .6, 1.2)]),
    "armswalk": (armswalk, [("base", a, w) for a in ("放下", *ARMS) for w in ("前0.2", "左0.1", "右0.1", "轉1.0")]),
    "heading": (heading, [(f, d) for f in (False, True) for d in (0, 30, -30)]),
    "turnstop": (turnstop, [(False,), (True,)]),
    "switch": (switch, [("base", "t_test", (.3, 0, 0)), ("base", "t_test", (0, 0, .8))]),
    "faults": (faults, [(w, v) for w in ("IMU 斷", "馬達斷0.5秒", "轉接程式出錯", "讀值卡住") for v in ((.2, 0, 0), (0, 0, 0))]
               + [("轉接程式出錯", v, p) for p in (.1, .2, .3, .5) for v in ((.2, 0, 0), (0, 0, 0))]
               + [(w, (.3, 0, 0), p) for w in ("IMU 斷", "馬達斷0.5秒", "讀值卡住", "轉接程式出錯") for p in (.3, .5)]),
    "long": (long, [("base",), ("t_test",)]),
    "armspatch": (armspatch, [(o, w) for o in ("", "quiet_stand", "push_early", "quiet_stand+push_early+push_switch") for w in ("前0.2", "左0.1")]),
    "stop": (stop, [(n, s, v) for n in ("base", "t_test") for s in (True, False) for v in ((.1, 0, 0), (.3, 0, 0), (0, 0, 1.0))]),
}


def run(job):
    name, args, seed = job
    try:
        return name, args, "ok", CASES[name][0](seed, *args)
    except Fell as e:
        return name, args, "倒", f"seed {seed}：{e}"
    except RuntimeError as e:
        return name, args, "流程不對", f"seed {seed}：{e}"


def main():
    todo = []
    for x in sys.argv[1:]:
        n, _, part = x.partition(":")
        if n not in CASES:
            sys.exit(f"沒有 {n}")
        lo, _, hi = part.partition("-")
        todo += [(n, a) for a in (CASES[n][1][int(lo):int(hi or lo) + 1] if part else CASES[n][1])]
    if not todo:
        for n, (_, a) in CASES.items():
            print(f"{n}：{len(a)} 格")
        return
    t0 = time.time()
    jobs = [(n, a, s) for n, a in todo for s in range(N)]
    got = {x: [] for x in todo}
    with mp.get_context("spawn").Pool(PROCS, maxtasksperchild=2) as p:
        for x in p.imap_unordered(run, jobs):
            q = got[x[:2]]
            q.append(x[2:])
            if len(q) == N:
                ok = [d for k, d in q if k == "ok"]
                txt = "  ".join(f"{k} {np.mean([o[k] for o in ok]):.2f}（{np.min([o[k] for o in ok]):.2f}～{np.max([o[k] for o in ok]):.2f}）"
                                for k in ok[0]) if ok else ""
                print(f"{x[0]} {x[1]} | 倒 {sum(k == '倒' for k, _ in q)}/{N}、流程不對 {sum(k == '流程不對' for k, _ in q)} | {txt}"
                      + "".join(f"\n      {k} {d}" for k, d in q if k != "ok"), flush=True)
    mb = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss / 1024
    print(f"（{time.time() - t0:.0f} 秒，每個行程最多 {mb:.0f} MB）", flush=True)


if __name__ == "__main__":
    main()
