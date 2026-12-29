"""誰控制馬達：MOTION → ENTER → HOLD → POLICY → EXIT → MOTION。純 Python，不碰 ROS、不碰馬達。

policy_node（實機）和 tools/sim_run.py（MuJoCo）用同一份：每 20 ms 呼叫一次 tick(感測資料)，照回傳的 Out 做。

控制哪些馬達由 policy 自己宣告（policy.yaml 的 joints，一定包含 12 顆腿），下面說的「它的馬達」就是那些。
其他的一直歸 motion 和策略。Controller.ids 是現在 policy 控制的 ID，motion、walking、policy_node 都照它擋。

  MOTION  全部歸 motion／傳統走路，這裡不送目標。有人要求 policy 時先載入、檢查，過了才進場
  ENTER   它的馬達移到 policy 站姿（ramp_s 秒；手離很遠時會更久）。腿要從 stand 開始，手腰頭從哪裡開始都可以
  HOLD    停在 policy 站姿：等搖晃停下 → IMU 歸零 → 用加速度計確認站正
  POLICY  轉接程式控制。停止中（stopping）也在這個狀態，等站穩才退場
  EXIT    它的馬達從現在的位置回 stand（每次重讀 stand.ini），完成後還給 motion。頭沒有 stand、
          policy.yaml 的 exit_hold 宣告的（例如手上拿著東西），停在最後的目標不動；
          有排下一個 policy 就直接進場，新的沒有要控制的先還給 motion
  LOST    馬達沒資料。什麼都不送，讀回來後看扭力：開著 → EXIT；關著 → MOTION、不動

所有自動停掉的情形都不鎖定，再 policy_on() 就會重新檢查、進場。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields

import numpy as np
import yaml

from . import safety
from .adapters.base import STAND, Sensors
from .command import CommandLayer
from .robots import kid_joints as jm
from .robots import parts

MOTION, ENTER, HOLD, POLICY, EXIT, LOST = "MOTION", "ENTER", "HOLD", "POLICY", "EXIT", "LOST"
STILL_VEL = 3                              # 馬達速度的原始值（約 4°/s），以下當作停著


@dataclass
class Config:
    robot: str = "kid"
    enter_ramp_s: float = 3.0          # stand → policy 站姿
    exit_ramp_s: float = 3.0           # policy → stand
    settle_s: float = 1.0              # HOLD 總時間
    zero_at_s: float = 0.5             # HOLD 開始後多久才歸零 IMU（先等搖晃停下）
    zero_wait_s: float = 1.0           # 歸零沒生效時，最多再等多久
    zero_ok_deg: float = 3.0           # 歸零後的四元數要小於幾度
    fault_plant_s: float = 0.0         # policy 自動停掉時，先用這麼短的時間把腳放回 policy 站姿，再慢慢回 stand（0 = 不做）
    exit_settle_s: float = 0.5         # 回到 stand 後停多久才還給 motion
    upper_max_dps: float = 30.0        # 進退場時手、腰、頭每秒最多幾度，離太遠就把時間拉長（要比 ramp_profile_vel 的 41°/s 慢）
    ramp_profile_vel: int = 30         # 進退場時的 Profile Velocity（0 = 不限速，POLICY 時一定是 0）
    max_ref_dev_deg: float = 8.0       # 進場前：加速度計跟 policy 站姿的參考差
    start_tilt_deg: float = 15.0       # 進場前（還在 stand）：粗略看有沒有站著
    stand_tol_deg: float = 5.0         # 進場前：每顆腿馬達離 stand 多少以內
    walking_quiet_s: float = 0.3       # 進場前：多久沒有收到腿的指令，才算傳統走路／motion 已經停了
    max_tilt_deg: float = 30.0
    stale_s: float = 0.2
    frozen_cycles: int = 10
    stop_timeout_s: float = 12.0       # policy_off 等站穩最多多久（s2WSF 停下後偶爾多踏幾次，模擬最久 11.6 s）

    @classmethod
    def from_yaml(cls, path: str) -> "Config":
        with open(path, encoding="utf-8") as f:
            d = (yaml.safe_load(f) or {}).get("state_machine", {})
        bad = set(d) - {x.name for x in fields(cls)}
        if bad:
            raise ValueError(f"{path} 的 state_machine 有不認得的欄位：{sorted(bad)}")
        return cls(**d)


@dataclass
class Out:
    goal: dict | None = None           # {ID: 刻度}，policy 控制的全部；None = 這一圈不要送
    profile_vel: int = 0
    zero_imu: bool = False             # True = 請做一次 IMU 硬體歸零


class Controller:
    def __init__(self, store, cfg: Config = None, read_stand=None, log=None):
        self.store, self.cfg = store, cfg or Config()
        self.read_stand = read_stand or (lambda: jm.read_stand_ini(ids=jm.ALL_STAND_IDS))
        self.log = log or (lambda level, msg: None)        # log("info"|"warn", 訊息)
        self.cmd = CommandLayer()
        self.tilt = safety.TiltMeter()
        self.frozen = safety.FrozenCheck(self.cfg.frozen_cycles)
        self.state, self.t_state, self.now = MOTION, 0.0, 0.0
        self.pol = None                    # 現在用的 Policy
        self.next = None                   # 等著進場的 policy 名稱
        self.seq, self.fail = 0, ""        # 最近一個開／關要求的編號、它失敗的原因（"" = 沒失敗）
        self.req_walk, self.req_vel = False, (0.0, 0.0, 0.0)
        self.stop_t, self.stop_forever = None, False
        self.stand, self.goal, self.ramp_from = {}, {}, {}
        self.motion_goal, self.t_leg_cmd, self.motion_busy = {}, -1e9, False
        self.returned, self.back = 0, {}                   # 還過幾次、還回去的目標 {ID: 刻度}（None = 不在 stand）。之後有別的目標就拿掉
        self.n_clamp, self.plant = 0, 0.0
        self.tilt_deg = 0.0
        self._acc, self._zeroed, self._bad_tilt = [], False, 0

    # ── 外面呼叫的指令 ────────────────────────────────────────────────
    def policy_on(self, name: str, seq: int = 0) -> None:
        self.seq, self.fail = seq, ""
        same = self.pol is not None and self.pol.name == name and self.next is None
        if same and self.state in (ENTER, HOLD):
            return
        if same and self.state == POLICY:
            if self.stop_t is not None:                     # 剛要求關又要求開：以最後一個為準
                self.stop_t = None
                self.log("info", f"取消關閉，繼續用 {name}（站立）")
            return
        if self.next == name:
            return
        self.req_walk, self.req_vel = False, (0.0, 0.0, 0.0)
        if self.state == LOST:
            self._fail("馬達沒資料，不能開 policy")
            return
        self.next = name
        if self.state in (ENTER, HOLD):
            self._to(EXIT, f"改用 {name}")
        elif self.state == POLICY and self.stop_t is None:
            self._stop()

    def policy_off(self, seq: int = 0, forever: bool = False) -> None:
        """forever：策略當掉引起的關閉，沒有人會再呼叫一次，所以一直等到站穩為止。"""
        self.seq, self.fail = seq, ""
        self.next = None
        self.req_walk = False
        if self.state in (ENTER, HOLD):
            self._to(EXIT, "取消進場")
        elif self.state == POLICY:
            if self.stop_t is None:
                self._stop()
            self.stop_forever = self.stop_forever or forever

    def set_walk(self, on: bool) -> None:
        if on and not self._accepting():
            self.log("warn", "policy 沒開（或正在關），開始走的指令不生效")
            return
        self.req_walk = bool(on)

    def set_velocity(self, vx: float, vy: float, wz: float) -> None:
        v = (float(vx), float(vy), float(wz))
        if not all(math.isfinite(x) for x in v):
            self.log("warn", f"速度不是正常數字，忽略：{v}")
            return
        if not self._accepting():
            self.log("warn", "policy 沒開（或正在關），速度不生效")
            return
        changed, self.req_vel = v != self.req_vel, v
        if changed and self.next is None and self.pol is not None:
            self._warn_range()

    def client_lost(self) -> None:
        """策略結束或當掉。"""
        if self.state != MOTION or self.next:
            self.log("warn", "策略結束了 → 停下、腿回 stand")
            self.policy_off(self.seq, forever=True)

    def legs_torque_off(self) -> None:
        """有人把腿的扭力關掉：立刻結束，不再送腿的目標。"""
        self.next = None
        if self.state != MOTION:
            self._fail("腿的扭力被關掉")
            self._to(MOTION)

    def commanded(self, ids) -> None:
        """有人（motion、傳統走路、策略）動了不歸 policy 的馬達。"""
        if parts.LEGS & set(ids):
            self.t_leg_cmd = self.now
        for m in ids:                                       # 之後在哪由 motion 自己記
            self.back.pop(m, None)

    def saw_goals(self, goals: dict) -> None:
        """每圈呼叫：馬達現在的目標。"""
        self.motion_goal = goals
        self.back = {m: g for m, g in self.back.items() if g is None or goals.get(m) == g}      # 目標變了（例如重開扭力）就不算數

    # ── 狀態 ──────────────────────────────────────────────────────────
    @property
    def owner(self) -> str:
        return "motion" if self.state == MOTION else "policy"

    @property
    def ids(self) -> list:
        """現在歸 policy 的馬達 ID。"""
        return [] if self.state == MOTION else self.pol.ids

    def ready(self) -> bool:
        return self.state == POLICY and self.next is None and self.stop_t is None

    def stable(self) -> bool:
        return self.state == POLICY and self._stable_now()

    def status(self) -> dict:
        c = self.cmd.cur if self.state == POLICY else (0.0, 0.0, 0.0)
        L = self.pol.adapter.limits if self.pol and self.state != MOTION else None
        return dict(limits=[round(float(x), 3) for x in (L.vx_min, L.vx_max, L.vy_max, L.wz_forward, L.wz_inplace)] if L else None,
                    state=self.state, policy=self.pol.name if self.pol and self.state != MOTION else "", next=self.next or "",
                    ids=self.ids, ready=self.ready(), walk=self.req_walk, stopping=self.stop_t is not None,
                    stable=self.stable(), vel=[round(float(x), 3) for x in c], tilt=round(float(self.tilt_deg), 1),
                    seq=self.seq, fail=self.fail, returned=self.returned,
                    goal=dict(self.back))

    # ── 一圈 ──────────────────────────────────────────────────────────
    def tick(self, s: Sensors) -> Out:
        self.now = s.now
        if self.state == MOTION:
            return self._tick_motion(s)
        if self.state == LOST:
            return self._tick_lost(s)
        if s.now - s.t_pos > self.cfg.stale_s:
            self._fail("腿的馬達沒資料")
            self._to(LOST)
            return Out()
        if self.state in (ENTER, HOLD):
            why = self._entry_fault(s)
            if why:
                self._fail(why)
                self._to(EXIT)
        return {ENTER: self._tick_enter, HOLD: self._tick_hold, POLICY: self._tick_policy, EXIT: self._tick_exit}[self.state](s)

    def _tick_motion(self, s) -> Out:
        if self.next is None:
            return Out()
        pol, err = self.store.poll(self.next)
        if err:
            self._fail(f"載入失敗：{err}")
            return Out()
        if pol is None:
            return Out()                                    # 還在載入
        why = self._why_not_start(s, pol)
        if why:
            self._fail("不能進場：" + why)
            return Out()
        self._start(s, pol)
        return self._tick_enter(s)

    def _start(self, s, pol) -> None:
        # 從「現在的目標」開始移動，不是從實際角度：站著時膝蓋會被體重壓低一點，改用實際角度會再往下沉。
        # 手夾著東西時，目標會比實際角度更裡面，改用實際角度就鬆手了。離目標遠又還在動，才從實際角度開始
        g = {**self.motion_goal, **({} if self.state == MOTION else self.goal)}
        near = {m: abs(g.get(m, 1e9) - s.pos[m]) < self.cfg.stand_tol_deg * jm.TPR * math.pi / 180 for m in pol.ids}
        near.update({m: near[m] or m in g and abs(s.vel.get(m, 1e9)) <= STILL_VEL for m in pol.ids if m not in parts.LEGS})
        legs = all(near[m] for m in jm.LEG_IDS)
        goal = {m: (g if (legs if m in parts.LEGS else near[m]) else s.pos)[m] for m in pol.ids}
        self._give_back([m for m in self.ids if m not in pol.ids], s)
        for m in pol.ids:
            self.back.pop(m, None)
        self.pol, self.next, self.goal = pol, None, goal
        self._to(ENTER, f"開 {pol.name}（控制{parts.text(pol.ids)}）")

    def _tick_enter(self, s) -> Out:
        a = self._ramp(self.pol.adapter.stance, self._ramp_time(self.pol.adapter.stance, self.cfg.enter_ramp_s))
        if a >= 1.0:
            self._to(HOLD)
        return Out(self._goal_int(), self.cfg.ramp_profile_vel)

    def _tick_hold(self, s) -> Out:
        c, t = self.cfg, self.now - self.t_state
        out = Out(self._goal_int(), c.ramp_profile_vel)
        if not self._zeroed:
            if t >= c.zero_at_s - 1e-9:
                self._zeroed = out.zero_imu = True
            return out
        self._acc.append(s.acc)
        if t < c.settle_s - 1e-9:
            return out
        ang = safety.quat_angle_deg(s.quat)
        if not ang < c.zero_ok_deg:
            if t > c.settle_s + c.zero_wait_s:
                self._fail(f"IMU 歸零沒生效（還差 {ang:.1f}°）")
                self._to(EXIT)
            return out
        acc = np.mean(self._acc[-20:], axis=0)
        dev = self.pol.adapter.gravity_dev_deg(acc)
        if not dev <= c.max_ref_dev_deg:
            self._fail(f"沒站正（差 {dev:.1f}°，上限 {c.max_ref_dev_deg:g}°）")
            self._to(EXIT)
            return out
        self.tilt.set_reference(acc)
        self.frozen.reset()
        self.stop_t, self.stop_forever, self.n_clamp = None, False, 0
        self.cmd.use(self.pol.adapter.limits, self.pol.slew)
        try:
            self.pol.adapter.reset()
        except Exception as e:                              # 別人寫的程式，什麼錯都要接住
            self._fail(f"轉接程式 reset 出錯：{type(e).__name__}：{e}")
            self._to(EXIT)
            return out
        self._to(POLICY, f"{self.pol.name} 開好了（站立，跟參考差 {dev:.1f}°）")
        self._warn_range()
        return self._tick_policy(s)

    def _tick_policy(self, s) -> Out:
        c = self.cfg
        why = ""
        self.tilt_deg = self.tilt.deg(s.quat)
        if s.now - s.t_imu > c.stale_s:
            why = "IMU 沒資料"
        elif self.frozen.frozen(s.pos, self.goal, jm.LEG_IDS):
            why = f"馬達讀值卡住 {self.frozen.n} 圈"
        elif not self.tilt_deg <= c.max_tilt_deg:
            why = f"傾角 {self.tilt_deg:.0f}° 超過 {c.max_tilt_deg:g}°"
        else:
            why = self._upper_lost(s)
        off = [m for m in self.ids if m not in parts.LEGS and s.torque.get(m) is False]
        if off and not why and self.stop_t is None:          # 腿被關是另外處理（馬上結束）；手被關還能平衡，正常停下
            self.policy_off(self.seq, forever=True)
            self._fail(f"{parts.text(off)}的扭力被關掉 → 停下，回 stand")
        if not why:
            self.cmd.walk = self.req_walk and self.stop_t is None and self.next is None
            self.cmd.want = self.req_vel
            cmd = self.cmd.step()
            try:
                goal, n = safety.clean_targets(self.pol.adapter.step(s, cmd), self.pol.ids, self.pol.adapter.stance, self.pol.span)
                stable = bool(self.pol.adapter.is_stable()) and cmd.mode == STAND
            except Exception as e:
                why = f"轉接程式出錯：{type(e).__name__}：{e}"
        if why:
            self.next = None
            self._fail(why + " → policy 停掉，慢慢回 stand")
            fallen = self.tilt_deg > c.max_tilt_deg         # 已經倒了就不要快速動
            self._to(EXIT, from_actual=dict(s.pos) if fallen else None)
            self.plant = 0.0 if fallen else c.fault_plant_s
            return self._tick_exit(s)
        self.goal, self.n_clamp = dict(goal), self.n_clamp + n
        if self.stop_t is not None:
            if stable:
                self._to(EXIT, "站穩了，退場")
            elif self.now - self.stop_t > c.stop_timeout_s and not self.stop_forever:
                self.stop_t, self.next = None, None
                self.req_walk = False
                self._fail(f"{c.stop_timeout_s:g} 秒內等不到站穩，不退場，policy 繼續平衡")
        return Out(goal, 0)

    def _tick_exit(self, s) -> Out:
        if self.plant > 0:                                  # 走到一半停掉：先把抬著的腳放下
            if self._ramp(self.pol.adapter.stance, self.plant) >= 1.0:
                self.plant, self.t_state, self.ramp_from = 0.0, self.now, dict(self.goal)
            return Out(self._goal_int(), 0)
        target = {m: self.ramp_from[m] if m in self.pol.hold else self.stand.get(m, self.ramp_from[m]) for m in self.ids}
        sec = self._ramp_time(target, self.cfg.exit_ramp_s)
        a = self._ramp(target, sec)
        out = Out(self._goal_int(), self.cfg.ramp_profile_vel)
        if a < 1.0 or self.now - self.t_state < sec + self.cfg.exit_settle_s - 1e-9:
            return out
        if self.next is not None:                           # 換 policy：不經過 MOTION，中間 motion 不會搶到腿
            pol, err = self.store.poll(self.next)
            if pol is None and err is None:
                return out
            why = f"載入失敗：{err}" if err else self._why_not_start(s, pol, queued=True)
            if not why:
                self._start(s, pol)
                return self._tick_enter(s)
            self._fail("換 policy 失敗，" + why)
        stay = f"（{parts.text(self.pol.hold)}停在原地）" if self.pol.hold else ""
        self._to(MOTION, f"回到 stand{stay}，{parts.text(self.ids)}還給 motion", s=s)
        return out

    def _tick_lost(self, s) -> Out:
        if s.now - s.t_pos > self.cfg.stale_s or any(m not in s.torque for m in jm.LEG_IDS):
            return Out()
        off = [m for m in jm.LEG_IDS if not s.torque[m]]
        if off:
            self.fail = f"馬達斷過電（ID {off} 扭力是關的），不動。扶好後重新開扭力、回 stand"
            self.log("warn", self.fail)
            self.motion_goal = {}
            self._to(MOTION)
            return Out()
        self._to(EXIT, "馬達讀回來了，扭力還開著", from_actual=dict(s.pos))
        if self.pol is not None and safety.acc_tilt_deg(s.acc) <= self.cfg.start_tilt_deg:
            self.plant = self.cfg.fault_plant_s
        return self._tick_exit(s)

    # ── 小工具 ────────────────────────────────────────────────────────
    def _accepting(self) -> bool:
        if self.next is not None:
            return True
        return self.state in (ENTER, HOLD) or (self.state == POLICY and self.stop_t is None)

    def _stop(self) -> None:
        self.stop_t, self.stop_forever = self.now, False

    def _stable_now(self) -> bool:
        try:
            return bool(self.pol.adapter.is_stable())
        except Exception:
            return False

    def _fail(self, why: str) -> None:
        self.fail, self.next = why, None
        self.req_walk = False
        self.log("warn", why)

    def _warn_range(self) -> None:
        self.cmd.want = self.req_vel
        lim, self.cmd.lim = self.cmd.lim, self.pol.adapter.limits
        got = self.cmd.clamped()
        self.cmd.lim = lim
        if any(abs(a - b) > 1e-9 for a, b in zip(got, self.req_vel)):
            self.log("warn", "速度超過 %s 的範圍，(%.2f, %.2f, %.2f) 改成 (%.2f, %.2f, %.2f)" % (self.pol.name, *self.req_vel, *got))

    def _give_back(self, ids, s=None) -> None:
        """還給 motion。s = 感測資料：現在就停在 self.goal；沒給 = 不在 stand（扭力被關掉等）。"""
        if ids:
            self.returned += 1
            now = {m: int(round(self.goal[m])) if s and s.torque.get(m) else None for m in ids}
            self.back.update(now)
            self.motion_goal = {**self.motion_goal, **{m: g for m, g in now.items() if g is not None}}

    def _to(self, state: str, why: str = "", from_actual: dict = None, s=None) -> None:
        self.log("info", f"{self.state} → {state}" + (f"：{why}" if why else ""))
        if state == MOTION:
            self._give_back(self.ids, s)
        self.state, self.t_state = state, self.now
        if state in (ENTER, EXIT):
            if from_actual:
                self.goal = {m: self.goal[m] if m in self.pol.hold else from_actual.get(m, self.goal[m]) for m in self.ids}
            self.ramp_from, self.plant = dict(self.goal), 0.0
        if state in (ENTER, HOLD):
            self._acc, self._zeroed, self._bad_tilt = [], False, 0
        if state in (EXIT, MOTION, LOST):
            self.stop_t, self.stop_forever = None, False
        if state == EXIT:
            try:
                self.stand = {m: float(t) for m, t in self.read_stand().items()}
            except Exception as e:                          # 讀不到就用上一次的，腿不能停在半路
                self.log("warn", f"讀 stand 失敗（{e}），用進場時的 stand")

    def _ramp(self, target: dict, sec: float) -> float:
        a = 1.0 if sec <= 0 else min(1.0, (self.now - self.t_state) / sec)
        self.goal = {m: self.ramp_from[m] * (1 - a) + target[m] * a for m in self.ids}
        return a

    def _ramp_time(self, target: dict, sec: float) -> float:
        d = max((abs(target[m] - self.ramp_from[m]) for m in self.ids if m not in parts.LEGS), default=0.0)
        return max(sec, d / jm.TPR * 180 / math.pi / self.cfg.upper_max_dps)

    def _goal_int(self) -> dict:
        return {m: int(round(t)) for m, t in self.goal.items()}

    def _entry_fault(self, s) -> str:
        """進場途中的檢查。這時四元數還是舊的零點，傾角用加速度計，連續 5 圈才算（單次震動不算）。"""
        if s.now - s.t_imu > self.cfg.stale_s:
            return "進場時 IMU 沒資料"
        off = [m for m in self.ids if m not in parts.LEGS and s.torque.get(m) is False]
        if off or self._upper_lost(s):
            return self._upper_lost(s) or f"進場時{parts.text(off)}的扭力被關掉"
        self._bad_tilt = self._bad_tilt + 1 if not safety.acc_tilt_deg(s.acc) <= self.cfg.max_tilt_deg else 0
        return "進場時傾斜太大" if self._bad_tilt >= 5 else ""

    def _upper_lost(self, s) -> str:
        """手、腰、頭讀不到（腿讀不到另外進 LOST）。腿還在，所以可以慢慢回 stand。"""
        no = [m for m in self.ids if m not in s.pos]
        return f"{parts.text(no)}的馬達沒資料" if no else ""

    def _why_not_start(self, s, pol, queued: bool = False) -> str:
        c, more = self.cfg, set(pol.ids) - set(self.ids)      # more：現在還歸 motion，要拿過來的
        if s.now - s.t_pos > c.stale_s or any(m not in s.pos for m in jm.LEG_IDS):
            return "腿的馬達讀不到"
        if s.now - s.t_imu > c.stale_s:
            return "IMU 沒資料"
        no = [m for m in pol.ids if m not in s.pos]
        if no:
            return f"{parts.text(no)}的馬達讀不到"
        off = [m for m in pol.ids if not s.torque.get(m, False)]
        if off:
            return f"{parts.text(off)}的扭力沒開"
        if self.motion_busy and (not queued or more):       # queued：policy 之間切換，沒有要從 motion 拿新的，手的清單可以繼續播
            return "動作還在播"
        if not queued and s.now - self.t_leg_cmd < c.walking_quiet_s:
            return "傳統走路或 motion 還在動腿"
        t = safety.acc_tilt_deg(s.acc)
        if not t <= c.start_tilt_deg:
            return f"沒站正（傾斜 {t:.0f}°）"
        try:
            self.stand = {m: float(x) for m, x in self.read_stand().items()}
        except Exception as e:
            return f"讀不到 stand：{e}"
        d = {m: abs(s.pos[m] - self.stand[m]) / jm.TPR * 180 / math.pi for m in jm.LEG_IDS}
        w = max(d, key=d.get)
        return f"腿不在 stand（ID {w} 差 {d[w]:.0f}°），先回 stand" if d[w] > c.stand_tol_deg else ""
