"""狀態機的流程和安全觸發，用假機器人（腿立刻到目標、假 policy），不需要 MuJoCo。"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rl_control import state_machine as sm  # noqa: E402
from rl_control.adapters.base import FORWARD, INPLACE, STAND, BaseAdapter, Command, Limits, Sensors  # noqa: E402
from rl_control.command import CommandLayer  # noqa: E402
from rl_control.loader import Policy, PolicyError, PolicyStore, folder_of, load  # noqa: E402
from rl_control.robots import kid_joints as jm  # noqa: E402
from rl_control.robots.parts import text, to_ids  # noqa: E402
from rl_control.safety import clean_targets  # noqa: E402

LIM = Limits(-0.3, 0.4, 0.1, 0.47, 1.1)
STAND_T = {m: 2048.0 for m in jm.LEG_IDS}


class Fake(BaseAdapter):
    def __init__(self, off=50):
        self.ids, self.limits = list(jm.LEG_IDS), LIM
        self.stance = {m: 2048 + (off if m not in jm.ANKLE_ROLL_IDS else 0) for m in self.ids}
        self.resets, self.k, self.boom, self.never, self.cmd = 0, 0, None, False, None

    def reset(self):
        self.resets += 1
        self.calm = 0

    def step(self, s, cmd):
        self.k += 1
        self.cmd = cmd
        if self.boom == "raise":
            raise KeyError("壞了")
        out = {m: t + (20 * (self.k // 5 % 2) if cmd.mode != STAND else 0) for m, t in self.stance.items()}
        if self.boom == "nan":
            out[12] = float("nan")
        if self.boom == "missing":
            out.pop(12)
        self.calm = self.calm + 1 if cmd.mode == STAND else 0
        return out

    def is_stable(self):
        return self.calm >= 25 and not self.never


class Store:
    def __init__(self):
        self.p = {n: Policy(n, "", Fake(o), (0.4, 0.2, 1.2)) for n, o in (("a", 50), ("b", -80))}
        self.wait = 0

    def poll(self, n):
        if self.wait:
            self.wait -= 1
            return None, None
        return (self.p[n], None) if n in self.p else (None, "沒有這個")


class Rig:
    def __init__(self):
        self.store, self.logs = Store(), []
        self.c = sm.Controller(self.store, sm.Config(), lambda: dict(STAND_T), lambda lv, m: self.logs.append((lv, m)))
        self.s = Sensors(now=10.0, pos=dict(STAND_T), vel={m: 0 for m in jm.LEG_IDS}, acc=(0, 0, 1.0), quat=(.7, 0, 0, .7),
                         torque={m: True for m in jm.LEG_IDS})
        self.motor = self.imu = self.moves = True
        self.states, self.zeros, self.last, self.max_jump = [], 0, None, 0.0

    def run(self, sec=0.02, until=None):
        for _ in range(int(round(sec / 0.02))):
            self.s.now += 0.02
            if self.motor:
                self.s.t_pos = self.s.now
            if self.imu:
                self.s.t_imu = self.s.now
            self.ids0 = self.c.ids                        # 還回去的那一圈，ids 已經清空
            o = self.c.tick(self.s)
            if o.zero_imu:
                self.zeros += 1
                self.s.quat = (1.0, 0, 0, 0)
            if o.goal is not None:
                assert sorted(o.goal) == (self.c.ids or self.ids0)
                if self.last:
                    self.max_jump = max(self.max_jump, max(abs(o.goal[m] - self.last[m]) for m in o.goal if m in self.last))
                self.last = o.goal
                if self.moves:
                    self.s.pos = {**self.s.pos, **{m: float(t) for m, t in o.goal.items()}}
            if not self.states or self.states[-1] != self.c.state:
                self.states.append(self.c.state)
            if until and until():
                return True
        return until is None

    def on(self, n="a"):
        self.c.policy_on(n, 1)
        assert self.run(6, self.c.ready), self.c.status()
        return self.store.p[n].adapter


@pytest.fixture
def g():
    return Rig()


def test_normal_cycle(g):
    ad = g.on()
    assert g.zeros == 1 and ad.resets == 1 and ad.cmd.mode == STAND
    g.c.set_velocity(0.2, 0, 0)
    g.run(1)
    assert ad.cmd.mode == STAND                       # 只送速度不會走
    g.c.set_walk(True)
    g.run(1)
    assert ad.cmd == Command(FORWARD, 0.2, 0.0, 0.0)
    g.c.set_walk(False)
    g.run(2)
    assert ad.cmd.mode == STAND and g.c.state == sm.POLICY and g.c.stable()
    g.c.set_walk(True)
    g.run(1)
    assert ad.cmd.mode == FORWARD and ad.resets == 1  # 直接再走，不重新進場
    g.c.policy_off(2)
    assert g.run(8, lambda: g.c.state == sm.MOTION)
    assert g.states == [sm.ENTER, sm.HOLD, sm.POLICY, sm.EXIT, sm.MOTION]
    assert g.s.pos == STAND_T and g.c.fail == "" and g.max_jump <= 20
    assert g.c.tick(g.s).goal is None


def test_velocity_reset_on_new_on(g):
    g.on()
    g.c.set_velocity(0.3, 0, 0)
    g.c.policy_off()
    g.run(8, lambda: g.c.state == sm.MOTION)
    ad = g.on()
    g.c.set_walk(True)
    g.run(1)
    assert ad.cmd == Command(INPLACE, 0, 0, 0)


def test_walk_during_entry_is_remembered(g):
    g.c.policy_on("a")
    g.run(1)
    g.c.set_velocity(0.1, 0, 0)
    g.c.set_walk(True)
    g.run(4.5)
    assert g.c.state == sm.POLICY and g.store.p["a"].adapter.cmd.mode == FORWARD


def test_off_during_entry(g):
    g.c.policy_on("a")
    g.run(1.5)
    g.c.policy_off()
    assert g.run(6, lambda: g.c.state == sm.MOTION) and sm.POLICY not in g.states and g.c.fail == "" and g.max_jump <= 2


def test_switch_while_walking(g):
    a = g.on()
    g.c.set_velocity(0.3, 0, 0), g.c.set_walk(True), g.run(2)
    g.c.policy_on("b", 5)
    assert not g.c.ready()
    g.run(10, g.c.ready)
    assert g.c.pol.name == "b" and g.c.seq == 5 and a.cmd.mode == STAND and g.max_jump <= 20
    assert g.states == [sm.ENTER, sm.HOLD, sm.POLICY, sm.EXIT, sm.ENTER, sm.HOLD, sm.POLICY]     # 中間不經過 MOTION
    g.run(1)
    assert g.store.p["b"].adapter.cmd.mode == STAND


def test_walk_for_next_does_not_restart_old(g):
    a = g.on()
    g.c.set_velocity(0.3, 0, 0), g.c.set_walk(True), g.run(2)
    g.c.policy_on("b")
    g.c.set_velocity(0.1, 0, 0), g.c.set_walk(True)
    g.run(1.5)
    assert a.cmd.mode == STAND
    g.run(10, g.c.ready), g.run(1)
    assert g.store.p["b"].adapter.cmd.vx == pytest.approx(0.1)


def test_repeat_is_ignored(g):
    ad = g.on()
    g.c.set_velocity(0.2, 0, 0), g.c.set_walk(True), g.run(1)
    g.c.policy_on("a", 9)
    g.run(1)
    assert ad.cmd.vx == pytest.approx(0.2) and ad.resets == 1 and g.c.seq == 9 and g.c.ready()


def test_off_then_on_again(g):
    ad = g.on()
    g.c.set_velocity(0.2, 0, 0), g.c.set_walk(True), g.run(1)
    g.c.policy_off(), g.run(0.3), g.c.policy_on("a")
    g.run(3)
    assert g.c.ready() and ad.cmd.mode == STAND and ad.resets == 1


def test_off_timeout_keeps_policy(g):
    ad = g.on()
    ad.never = True
    g.c.policy_off(3)
    g.run(sm.Config().stop_timeout_s + 1)
    assert g.c.state == sm.POLICY and "等不到站穩" in g.c.fail and g.c.ready()
    g.c.client_lost()
    g.run(20)
    assert g.c.state == sm.POLICY and g.c.stop_t is not None          # 策略當掉：一直等
    ad.never = False
    assert g.run(6, lambda: g.c.state == sm.MOTION)


def test_ignored_when_off(g):
    g.c.set_walk(True), g.c.set_velocity(1, 0, 0)
    g.run(1)
    assert g.c.state == sm.MOTION and not g.c.req_walk and len(g.logs) == 2


@pytest.mark.parametrize("why,do", [
    ("馬達讀不到", lambda g: setattr(g, "motor", False)), ("IMU 沒資料", lambda g: setattr(g, "imu", False)),
    ("扭力沒開", lambda g: g.s.torque.update({14: False})), ("動作還在播", lambda g: setattr(g.c, "motion_busy", True)),
    ("還在動腿", lambda g: g.c.commanded([12])), ("沒站正", lambda g: setattr(g.s, "acc", (0.5, 0, 1.0))),
    ("腿不在 stand", lambda g: g.s.pos.update({13: 2048 + 100})),
    ("讀不到 stand", lambda g: setattr(g.c, "read_stand", lambda: 1 / 0))])
def test_refuse_start(g, why, do):
    g.run(1)
    do(g)
    if not (g.motor and g.imu):
        g.run(0.4)
    g.c.policy_on("a")
    g.run(0.04)
    assert why in g.c.fail and g.states == [sm.MOTION] and g.last is None
    assert not g.run(3, lambda: g.c.state != sm.MOTION)               # 不會之後自己進場


def test_load_error_and_wait(g):
    g.c.policy_on("zzz")
    g.run()
    assert "載入失敗" in g.c.fail
    g.store.wait = 20
    g.c.policy_on("a")
    g.run(0.2)
    assert g.c.state == sm.MOTION and g.c.fail == ""
    assert g.run(6, g.c.ready)


def test_switch_to_bad_policy_returns_to_stand(g):
    g.on()
    g.c.policy_on("zzz")
    assert g.run(8, lambda: g.c.state == sm.MOTION) and "載入失敗" in g.c.fail and g.s.pos == STAND_T


@pytest.mark.parametrize("why,do", [
    ("傾角", lambda g: setattr(g.s, "quat", (math.cos(.3), math.sin(.3), 0, 0))), ("IMU", lambda g: setattr(g, "imu", False)),
    ("卡住", lambda g: setattr(g, "moves", False)), ("KeyError", lambda g: setattr(g.c.pol.adapter, "boom", "raise")),
    ("正常數字", lambda g: setattr(g.c.pol.adapter, "boom", "nan")), ("關節不對", lambda g: setattr(g.c.pol.adapter, "boom", "missing")),
    ("nan", lambda g: setattr(g.s, "quat", (float("nan"),) * 4))])
def test_faults_in_policy(g, why, do):
    g.on()
    g.c.set_velocity(0.2, 0, 0), g.c.set_walk(True), g.run(1)
    do(g)
    g.run(0.4)
    assert g.c.state == sm.EXIT and why in g.c.fail
    g.moves = g.imu = True
    g.c.set_walk(True)
    assert g.run(6, lambda: g.c.state == sm.MOTION)
    assert not g.run(3, lambda: g.c.state != sm.MOTION)
    g.s.quat, g.c.motion_goal = (1.0, 0, 0, 0), {}
    if g.store.p["a"].adapter.boom is None:                           # 不鎖定：再開就好
        g.on()


def test_standing_still_is_not_frozen(g):
    g.on()
    g.run(5)                                                          # 站著，刻度完全不變
    assert g.c.ready() and g.c.fail == ""


def test_yaw_is_not_tilt(g):
    g.on()
    g.s.quat = (math.cos(1.5), 0, 0, math.sin(1.5))
    g.run(1)
    assert g.c.state == sm.POLICY and g.c.tilt_deg < 0.1


@pytest.mark.parametrize("torque", [True, False])
def test_motor_lost(g, torque):
    g.on()
    g.motor = False
    g.s.torque = {}
    g.run(1)
    assert g.c.state == sm.LOST and g.c.tick(g.s).goal is None
    g.c.policy_on("a")
    assert "沒資料" in g.c.fail
    g.s.pos = {m: t + 60 for m, t in g.s.pos.items()}
    g.motor, g.last = True, None
    g.run(0.1)
    assert g.c.state == sm.LOST                                       # 還沒查扭力前不動
    g.s.torque = {m: torque for m in jm.LEG_IDS}
    here = dict(g.s.pos)
    g.run()
    if torque:
        assert g.c.state == sm.EXIT and all(abs(g.last[m] - here[m]) <= 2 for m in here)     # 從實際角度開始
        assert g.run(6, lambda: g.c.state == sm.MOTION)
    else:
        assert g.c.state == sm.MOTION and g.last is None and "斷過電" in g.c.fail


def test_torque_off(g):
    g.on()
    g.c.legs_torque_off()
    assert g.c.state == sm.MOTION and g.c.tick(g.s).goal is None


def test_entry_faults(g):
    g.c.policy_on("a"), g.run(3.2)
    assert g.c.state == sm.HOLD
    g.s.acc = (0.2, 0, 1.0)                                           # 11°
    g.run(1.2)
    assert g.c.state == sm.EXIT and "沒站正" in g.c.fail
    assert g.run(5, lambda: g.c.state == sm.MOTION)
    g.s.acc = (0, 0, 1)
    g.c.policy_on("a"), g.run(1)
    g.s.acc = (1, 0, 0.5)
    g.run(0.2)
    assert g.c.state == sm.EXIT and "傾斜" in g.c.fail


# ── 指令層 ──────────────────────────────────────────────────────────
def layer():
    c = CommandLayer()
    c.use(LIM)
    c.walk = True
    return c


def test_slew_and_mode_switch():
    c = layer()
    c.want = (0.0, 0.0, 1.1)
    for _ in range(100):
        k = c.step()
    assert k == Command(INPLACE, 0, 0, 1.1)
    prev = (0.0, 0.0, 1.1)
    for want in ((0.3, 0, 1.1), (0, 0, -1.1), (-0.3, 0.1, 0), (0.3, -0.1, -0.4), (0, 0, 1.1)):
        c.want = want
        for _ in range(200):
            k = c.step()
            now = (k.vx, k.vy, k.wz)
            assert all(abs(a - b) <= d * 0.02 + 1e-9 for a, b, d in zip(now, prev, (0.4, 0.2, 1.2)))
            assert (k.mode == FORWARD) == bool(k.vx or k.vy)
            assert k.mode != FORWARD or abs(k.wz) <= 0.47 + 1e-9
            prev = now
        assert now == pytest.approx(c.clamped())


def test_clamp():
    c = layer()
    c.want = (2.0, 1.0, 3.0)
    assert c.clamped() == (0.4, 0.1, 0.47)
    c.want = (0, 0, -3.0)
    assert c.clamped() == (0, 0, -1.1)


# ── 控制不只腿的 policy ─────────────────────────────────────────────
BODY = list(jm.ALL_STAND_IDS)
ARMS = [m for m in BODY if m not in jm.LEG_IDS]


class FakeFull(Fake):
    def __init__(self, ids):
        super().__init__(30)
        self.ids = list(ids)
        self.stance = {m: self.stance.get(m, 2100) for m in ids}


@pytest.fixture
def f():
    """a、b 只控制腿，full 控制 1～21，all 連頭也控制。手一開始在別的地方。"""
    g = Rig()
    for n, ids in (("full", BODY), ("all", range(1, 24))):
        g.store.p[n] = Policy(n, "", FakeFull(ids), (0.4, 0.2, 1.2))
    g.c.read_stand = lambda: {m: 2048.0 for m in BODY}
    g.s.pos.update({m: 2048.0 for m in range(1, 24)})
    g.s.pos[1], g.s.pos[22] = 3500.0, 1900.0
    g.s.torque = {m: True for m in range(1, 24)}
    g.c.saw_goals({m: int(t) for m, t in g.s.pos.items()})
    return g


def on(g, n, sec=20):
    g.c.policy_on(n)
    assert g.run(sec, g.c.ready), g.c.status()


def test_full_body_cycle(f):
    f.c.policy_on("full")
    f.run()
    assert f.c.status()["ids"] == BODY and f.c.state == sm.ENTER
    p, fast = f.last[1], 0.0
    while not f.c.ready():
        f.run()
        fast, p = max(fast, abs(f.last[1] - p)), f.last[1]
    assert fast <= 30 * jm.TPR * math.pi / 180 * 0.02 + 1 and f.c.now - 10 > 4.0      # 手離很遠：慢慢移，時間拉長
    assert f.s.pos[22] == 1900 and 22 not in f.last                                  # 頭不歸它
    f.c.policy_off()
    assert f.run(12, lambda: f.c.state == sm.MOTION)
    d = f.c.status()
    assert d["ids"] == [] and d["returned"] == 1 and d["goal"] == {m: 2048 for m in BODY} and all(f.s.pos[m] == 2048 for m in BODY)


def test_head_has_no_stand(f):
    on(f, "all")
    assert f.s.pos[22] == 2100
    f.c.policy_off()
    assert f.run(12, lambda: f.c.state == sm.MOTION) and f.c.back[22] == 2100        # 停在原地


def test_switch_full_to_legs_gives_arms_back(f):
    on(f, "full")
    f.c.policy_on("a")
    assert f.run(12, lambda: f.c.pol.name == "a")
    d = f.c.status()
    assert d["ids"] == jm.LEG_IDS and d["returned"] == 1 and d["goal"] == {m: 2048 for m in ARMS}
    assert f.run(6, f.c.ready) and sorted(f.last) == jm.LEG_IDS and sm.MOTION not in f.states[1:]


def test_switch_legs_to_full(f):
    on(f, "a")
    f.c.motion_busy = True                          # 手的清單還在播：只有腿的可以換，要拿手的不行
    on(f, "b")
    f.c.policy_on("full")
    assert f.run(12, lambda: f.c.state == sm.MOTION) and "動作還在播" in f.c.fail and f.s.pos[1] == 3500
    f.c.motion_busy = False
    on(f, "a"), on(f, "full")
    assert f.c.ids == BODY and f.s.pos[1] == 2100


def test_arm_torque_off_stops_normally(f):
    on(f, "full")
    f.s.torque[5] = False
    f.run()
    assert f.c.state == sm.POLICY and not f.c.ready() and "手（5）的扭力被關掉" in f.c.fail
    assert f.run(12, lambda: f.c.state == sm.MOTION)
    assert f.c.back[5] is None and f.c.back[12] == 2048
    f.c.policy_on("full"), f.run()
    assert "手（5）的扭力沒開" in f.c.fail
    on(f, "a")                                      # 只用腿的不受影響


def test_leg_torque_off_full(f):
    on(f, "full")
    f.c.legs_torque_off()
    assert f.c.state == sm.MOTION and f.c.ids == [] and f.c.back == {m: None for m in BODY}


def test_arm_lost(f):
    on(f, "full")
    f.moves = False
    del f.s.pos[7]
    f.run()
    assert f.c.state == sm.EXIT and "手（7）的馬達沒資料" in f.c.fail
    assert f.run(12, lambda: f.c.state == sm.MOTION)
    f.c.policy_on("full"), f.run()
    assert "手（7）的馬達讀不到" in f.c.fail


def test_back_is_dropped_when_moved(f):
    on(f, "full"), f.c.policy_off(), f.run(15)
    g = {m: 2048 for m in range(1, 24)}
    f.c.saw_goals(dict(g))
    assert len(f.c.back) == 21
    f.c.commanded([3])
    f.c.saw_goals({**g, 4: 2300})                   # 例如關掉扭力再打開：目標變成那時的位置
    assert 3 not in f.c.back and 4 not in f.c.back and len(f.c.back) == 19


def test_hold_on_exit(f):
    """手上拿著東西：關、換 policy、倒了，手都停在最後的目標；腿和腰照樣回 stand。"""
    f.store.p["full"].hold = frozenset(range(1, 9))
    for end in ("off", "switch", "fall"):
        f.s.pos[1], f.s.quat, n = 3500.0, (.7, 0, 0, .7), f.c.returned
        f.c.saw_goals({m: int(t) for m, t in f.s.pos.items()})
        on(f, "full")
        f.s.pos[1] = 2300.0                          # 夾到東西：到不了目標 2100，但停著不動
        f.moves = False
        if end == "fall":
            f.s.quat = (0.7, 0.7, 0, 0)
        elif end == "off":
            f.c.policy_off()
        else:
            f.c.policy_on("a")
        g, sent = [], {}
        assert f.run(14, lambda: g.append(f.last.get(1, 2100)) or (1 in f.last and sent.update(f.last)) or 1 not in f.c.ids), (end, f.c.status())
        assert set(g) == {2100} and sent[9] == 2048 and sent[12] == 2048, end
        assert f.c.returned == n + 1 and f.c.back[1] == 2100 and f.c.back[9] == 2048
        f.moves = True
        f.s.pos.update({m: float(t) for m, t in sent.items() if m != 1})
        if end == "switch":
            assert f.run(6, f.c.ready)
            f.c.policy_off()
            assert f.run(12, lambda: f.c.state == sm.MOTION) and f.c.back[1] == 2100


@pytest.mark.parametrize("vel,start", [(0, 2600), (40, 2300)])
def test_start_keeps_grip(f, vel, start):
    """手夾著東西開 policy：目標比實際角度深，要從目標開始，不然會鬆手。還在動的才從實際角度開始。"""
    f.s.pos[1], f.s.vel[1] = 2300.0, vel
    f.c.saw_goals({**{m: int(t) for m, t in f.s.pos.items()}, 1: 2600})
    f.c.policy_on("full"), f.run()
    assert f.c.state == sm.ENTER and abs(f.last[1] - start) <= 1


def test_upper_range():
    st = {m: 2048 for m in BODY}
    out, n = clean_targets({**st, 1: 4000, 2: 4000, 12: 4000}, BODY, st, {1: 1500, 12: 1500})
    assert (out[1], out[2], out[12], n) == (3548, 2648, 2648, 3)                   # 1 有放寬、2 沒有、腿不能放寬
    assert clean_targets({**st, 1: -500}, BODY, st, {1: 4095})[0][1] == 0


def test_parts():
    assert to_ids("legs") == jm.LEG_IDS and to_ids("legs + arms") == [*range(1, 9), *range(10, 22)] and to_ids(["legs", 9]) == list(range(9, 22))
    assert text(BODY) == "手、腰、腿" and text([1, 22, 23]) == "手（1）、頭" and to_ids(9) == [9]
    for bad in ("leg", 0, 24, True, "", [None]):
        with pytest.raises(ValueError):
            to_ids(bad)


# ── 載入檢查 ────────────────────────────────────────────────────────
GOOD = "robot: kid\nadapter: ./adapter.py\nmodel: m.npz\n"
AD = """
from rl_control.adapters.base import BaseAdapter
from rl_control.robots import kid_joints as jm
class Adapter(BaseAdapter):
    def __init__(self, folder, model, params):
        self.ids = list(jm.LEG_IDS); self.stance = {m: 2048 for m in self.ids}
    def reset(self): pass
    def step(self, s, cmd): return dict(self.stance)
    def is_stable(self): return True
"""


@pytest.mark.parametrize("yml,ad,err", [
    (GOOD, AD, None), (GOOD + "joints: legs+arms\n", AD, "不一樣"), (GOOD + "joints: body\n", AD.replace("jm.LEG_IDS", "range(1, 22)"), None),
    (GOOD + "joints: legs+arms\nrange_deg: {arms: 120}\n", AD.replace("jm.LEG_IDS", "[*range(1, 9), *range(10, 22)]"), None),
    (GOOD + "joints: arms\n", AD, "一定要包含"), (GOOD + "joints: legs+hand\n", AD, "沒有 'hand'"), (GOOD, AD.replace("jm.LEG_IDS", "range(1, 22)"), "不一樣"),
    (GOOD + "joints: body\nexit_hold: arms\n", AD.replace("jm.LEG_IDS", "range(1, 22)"), None), (GOOD + "exit_hold: arms\n", AD, "不在 joints"),
    (GOOD + "exit_hold: legs\n", AD, "不能寫腿"), (GOOD + "exit_hold: hand\n", AD, "沒有 'hand'"),
    (GOOD + "range_deg: {legs: 90}\n", AD, "不能放寬腿"), (GOOD + "range_deg: {arms: 90}\n", AD, "不在 joints"), (GOOD + "range_deg: 90\n", AD, "range_deg 要寫成"),
    (GOOD + "abc: 1\n", AD, "不認得"), ("", AD, "空的"),
    (GOOD.replace("kid", "adult"), AD, "adult"), (GOOD.replace("m.npz", "x.npz"), AD, "找不到模型"),
    (GOOD.replace("./adapter.py", "zzz"), AD, "adapter 只能是"), (GOOD, "x = (", "SyntaxError"), (GOOD, "x = 1", "沒有 class"),
    (GOOD, AD.replace("dict(self.stance)", "{10: 1}"), "關節不對"), (GOOD, AD.replace("return dict(self.stance)", "raise OSError('x')"), "OSError"),
    (GOOD + "command_slew: [1, 2]\n", AD, "command_slew")])
def test_loader(tmp_path, yml, ad, err):
    d = tmp_path / "sr/Parameter/policy/up"
    d.mkdir(parents=True)
    (d / "policy.yaml").write_text(yml), (d / "adapter.py").write_text(ad), (d / "m.npz").write_text("")
    if err is None:
        assert load("sr/up", root=str(tmp_path)).adapter.is_stable()
    else:
        with pytest.raises(PolicyError, match=err):
            load("sr/up", root=str(tmp_path))
    st = PolicyStore(root=str(tmp_path), background=True)
    for _ in range(500):
        p, e = st.poll("sr/up")
        if p or e:
            break
        import time
        time.sleep(0.01)
    assert (p is None) == (err is not None)


def test_bad_names():
    for n in ("", "../x", "a/b/c", "/etc", "a b"):
        with pytest.raises(PolicyError):
            folder_of(n)


@pytest.mark.parametrize("name", ["strategy_example/own_walk", "strategy_example/patched_walk"])
def test_example_policies(name):
    """給項目負責人抄的範例：載得進去，走一段停下來會站穩，重來一次輸出一樣。"""
    ad = load(name).adapter
    s = Sensors(pos={m: float(t) for m, t in ad.stance.items()}, vel={m: 0.0 for m in ad.ids}, acc=(0.0, 0.0, 1.0))
    outs = []
    for _ in range(2):
        ad.reset()
        for k in range(300):
            s.now = k * 0.02
            t = ad.step(s, Command(FORWARD, 0.1, 0.0, 0.0) if 50 <= k < 150 else Command())
            assert set(t) == set(jm.LEG_IDS) and all(math.isfinite(v) for v in t.values())
            assert not (100 <= k < 150 and ad.is_stable())
        assert ad.is_stable()
        outs.append(t)
    assert outs[0] == outs[1]


def test_hold_example():
    """t_hold：開始 → 手抬起來 → 做完停住；做到一半叫停就停在半路。"""
    p = load("t_hold")
    ad, s0 = p.adapter, p.adapter.stance[1]
    assert p.hold == set(range(1, 9)) and not any(vars(ad.limits).values())
    s = Sensors(pos={m: float(t) for m, t in ad.stance.items()}, vel={m: 0.0 for m in ad.ids}, acc=(0.0, 0.0, 1.0))
    for stop, want in ((999, -200), (90, -100)):
        ad.reset()
        for k in range(300):
            s.now = k * 0.02
            t = ad.step(s, Command(1) if 50 <= k < 50 + (stop if stop == 999 else 38) else Command())
            assert not (50 <= k < 87 and ad.is_stable())
        assert ad.is_stable() and abs(t[1] - s0 - want) < 6
