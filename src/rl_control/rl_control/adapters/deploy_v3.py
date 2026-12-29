"""DeployV3 轉接程式：參考步態引導的走路模型（kid_v2 訓練的 KID-V3 系列）都用這支。

policy.yaml 的 params（沒寫就是關）：
  ref_gait          參考步態表檔名（必填，站姿、週期、速度範圍都從這裡讀，要跟模型成對）
  heading_k         A1 保持航向的強度（0 = 關）
  hold_restart      A1 每次開始走時把參考航向設成目前航向
  hold_err_max_deg  A1 航向誤差上限（°，0 = 不限）
  stop_settle_s     A2 前進中停下時先原地踏幾秒（0 = 關）
  push_switch       A3 站著被推時自動踏步
  push_early        A4 慢慢推也提早踏步（要 push_switch 一起開）
  quiet_stand       A5 站穩後把關節目標低通
  stable_tilt_deg、stable_w、stable_s   「站穩」的條件：傾角 <、晃動（rad/s）<、連續幾秒（預設 4、0.2、0.5）
"""

from __future__ import annotations

import math
import os

import numpy as np

from .base import BaseAdapter, Limits, STAND
from .deploy_v3_core import CTRL_DT, GRAVITY_REF, DeployV3

DEFAULTS = dict(ref_gait="", heading_k=0.0, hold_restart=False, hold_err_max_deg=0.0, stop_settle_s=0.0,
                push_switch=False, push_early=False, quiet_stand=False,
                stable_tilt_deg=4.0, stable_w=0.2, stable_s=0.5)


class Adapter(BaseAdapter):
    def __init__(self, folder: str, model: str, params: dict):
        bad = sorted(set(params) - set(DEFAULTS))
        if bad:
            raise ValueError(f"params 有不認得的欄位：{bad}（可用：{sorted(DEFAULTS)}）")
        p = {**DEFAULTS, **params}
        if not p["ref_gait"]:
            raise ValueError("params 要寫 ref_gait（參考步態表）")
        if p["push_early"] and not p["push_switch"]:
            raise ValueError("push_early 要跟 push_switch 一起開")
        if (p["hold_restart"] or p["hold_err_max_deg"]) and not p["heading_k"]:
            raise ValueError("hold_restart、hold_err_max_deg 要 heading_k 有開才有用")
        ref = os.path.join(folder, str(p["ref_gait"]))
        if not os.path.exists(ref):
            raise ValueError(f"找不到參考步態表 {ref}")
        self.core = DeployV3(model, ref, hold_k=float(p["heading_k"]), stop_settle_s=float(p["stop_settle_s"]),
                             push_switch=bool(p["push_switch"]), push_early=bool(p["push_early"]),
                             quiet_stand=bool(p["quiet_stand"]), hold_restart=bool(p["hold_restart"]),
                             hold_err_max_deg=float(p["hold_err_max_deg"]))
        c = self.core
        self.ids = list(c.ids)
        self.stance = {m: int(round(c.ref_tick[m])) for m in self.ids}
        self.limits = Limits(c.vx_min, c.vx_max, c.vy_max, c.fwd_wz_max, c.inp_wz_max)
        self.stable_tilt, self.stable_w, self.stable_s = (float(p[k]) for k in ("stable_tilt_deg", "stable_w", "stable_s"))
        self.obs = self.raw = None
        self.calm_t = 0.0

    def reset(self) -> None:
        self.core.reset(phi0=0.0)
        self.core.set_gravity_reference()
        self.calm_t = 0.0

    def step(self, s, cmd) -> dict:
        c = self.core
        c.request(cmd.mode, cmd.vx, cmd.wz, cmd.vy)
        ticks, self.obs, self.raw = c.step(pos_ticks=s.pos, vel_raw=s.vel, quat_wxyz=s.quat, gyr_dps=s.gyr)
        g = c.gravity(s.quat)
        tilt = math.degrees(math.acos(float(np.clip(np.dot(g, c.g_ref), -1.0, 1.0))))
        w = math.radians(float(np.linalg.norm((c.imu_rot @ np.asarray(s.gyr, dtype=float))[:2])))
        calm = (c.mode == STAND and c.want[0] == STAND and c.settle_left <= 0 and not c.push_rec
                and tilt < self.stable_tilt and w < self.stable_w)
        self.calm_t = self.calm_t + CTRL_DT if calm else 0.0
        return ticks

    def record(self) -> dict:
        c = self.core
        return dict(obs=self.obs.astype(np.float32), raw=self.raw.astype(np.float32), mode=c.mode, want=c.want[0],
                    quiet=c.quiet_sm is not None, push=c.push_rec)

    def is_stable(self) -> bool:
        return self.calm_t >= self.stable_s - 1e-9

    def gravity_dev_deg(self, acc) -> float:
        a = np.asarray(acc, dtype=float)
        n = float(np.linalg.norm(a))
        if n < 1e-6:
            return float("nan")
        g0 = -(self.core.imu_rot @ (a / n))
        r = np.asarray(GRAVITY_REF) / np.linalg.norm(GRAVITY_REF)
        return math.degrees(math.acos(float(np.clip(np.dot(g0, r), -1.0, 1.0))))
