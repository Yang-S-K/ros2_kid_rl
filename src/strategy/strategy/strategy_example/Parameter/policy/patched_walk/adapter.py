"""範例二：繼承內建的 deploy_v3，只改需要的地方。

用同一套訓練（KID-V3 系列）的模型就用這個寫法，補償全部照用，自己的調整寫在 step() 裡。
這裡示範：走路時兩腳踝的目標多加一點點，讓身體稍微前傾；停下時慢慢收回來。
"""
from rl_control.adapters import deploy_v3
from rl_control.adapters.base import STAND
from rl_control.robots import kid_joints as jm

LEAN_PER_S = 2.0                                # 前傾量每秒最多變幾度，不要一下子加上去


class Adapter(deploy_v3.Adapter):
    def __init__(self, folder, model, params):
        params = dict(params)
        self.lean_deg = float(params.pop("my_lean_deg"))      # 自己的先拿走，剩下的給 deploy_v3
        self.lean = 0.0
        super().__init__(folder, model, params)

    def reset(self):
        super().reset()
        self.lean = 0.0

    def step(self, s, cmd):
        ticks = super().step(s, cmd)
        want = 0.0 if cmd.mode == STAND else self.lean_deg
        d = LEAN_PER_S * 0.02
        self.lean += max(-d, min(d, want - self.lean))
        for i in (14, 20):                                    # 左右踝 pitch。角度變小 = 身體往前（模擬確認過）
            ticks[i] -= jm.DIR[i] * self.lean / 360 * 4096
        return ticks

    def is_stable(self):
        return super().is_stable() and self.lean == 0.0
