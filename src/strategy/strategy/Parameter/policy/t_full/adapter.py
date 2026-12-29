"""腿：跟 base 一樣（內建的 deploy_v3）。手：兩邊肩膀在 stand 前後慢慢擺 ±10°。其他停在 stand。"""
import math

from rl_control.adapters.deploy_v3 import Adapter as DeployV3
from rl_control.robots import kid_joints as jm

SHOULDERS, SWING, PERIOD = (1, 5), math.radians(10) * jm.TPR, 4.0          # ID、刻度、秒


class Adapter(DeployV3):
    def __init__(self, folder, model, params):
        super().__init__(folder, model, params)
        stand = jm.read_stand_ini(ids=jm.ALL_STAND_IDS)
        self.upper = {i: t for i, t in stand.items() if i not in self.stance}
        self.ids = self.ids + sorted(self.upper)
        self.stance = {**self.upper, **self.stance}
        self.k = 0

    def reset(self):
        super().reset()
        self.k = 0

    def step(self, s, cmd):
        legs = super().step(s, cmd)
        self.k += 1
        d = SWING * math.sin(2 * math.pi * self.k * 0.02 / PERIOD)
        return {**self.upper, **{i: self.upper[i] + d for i in SHOULDERS}, **legs}
