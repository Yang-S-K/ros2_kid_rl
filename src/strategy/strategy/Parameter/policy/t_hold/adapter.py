"""不走路的動作範例：sendbodyAuto(1) 開始，兩手 1.5 秒往前抬約 18°，抬完停住。腿一直用 base 站著，速度指令不理。

重點只有三個：
  1. 用 cmd.mode 判斷有沒有開始（不是 STAND 就是開始了），limits 全部填 0。
  2. 做到一半 is_stable() 回 False，做完、或被叫停時才看站穩了沒。waitPolicyDone() 就是看這個。
  3. 被叫停（sendbodyAuto(0) 或 policyOff()）時要能停下來站好。這裡是手停在現在的位置。
"""
from rl_control.adapters.base import STAND, Command, Limits
from rl_control.adapters.deploy_v3 import Adapter as DeployV3
from rl_control.robots import kid_joints as jm

MOVE, SEC = {1: -200, 5: 200}, 1.5                     # {ID: 刻度}、秒


class Adapter(DeployV3):
    def __init__(self, folder, model, params):
        super().__init__(folder, model, params)
        stand = jm.read_stand_ini(ids=jm.ALL_STAND_IDS)
        self.upper = {i: t for i, t in stand.items() if i not in self.stance}
        self.ids = self.ids + sorted(self.upper)
        self.stance = {**self.upper, **self.stance}
        self.limits = Limits()
        self.k, self.doing = 0.0, False

    def reset(self):
        super().reset()
        self.k, self.doing = 0.0, False

    def step(self, s, cmd):
        legs = super().step(s, Command(STAND))
        self.doing = cmd.mode != STAND and self.k < 1.0
        if self.doing:
            self.k = min(1.0, self.k + 0.02 / SEC)
        return {**self.upper, **{i: self.upper[i] + d * self.k for i, d in MOVE.items()}, **legs}

    def is_stable(self):
        return not self.doing and super().is_stable()
