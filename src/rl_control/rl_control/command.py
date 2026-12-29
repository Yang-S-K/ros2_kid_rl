"""指令層：把策略／網頁送來的速度，變成 policy 可以安全執行的指令。所有 policy 共用。

  1. 夾在這個 policy 的速度範圍內（夾到就記一條警告）
  2. 每秒最多變多少（slew），策略直接送一個大變化也不會讓機器人突然加速
  3. 決定模式：前進和左右都是 0 → 原地踏步；其他 → 前進。用「限制之後」的值判斷
  4. 前進中的旋轉上限比原地小，兩種模式交接時不讓旋轉速度突然跳：
       原地轉很快 → 要前進：先把旋轉降到前進的上限，才開始前進
       前進 → 要原地快轉：先把前進降到 0，才放寬旋轉上限
"""

from __future__ import annotations

from .adapters.base import FORWARD, INPLACE, STAND, Command, Limits

DEFAULT_SLEW = (0.4, 0.2, 1.2)             # vx、vy（m/s²）、wz（rad/s²）


def _clip(v, lo, hi):
    return min(max(v, lo), hi)


def _toward(cur, want, step):
    return want if abs(want - cur) <= step else cur + (step if want > cur else -step)


class CommandLayer:
    def __init__(self, dt: float = 0.02):
        self.dt = dt
        self.lim, self.slew = Limits(), DEFAULT_SLEW
        # False = 停止時直接要求站立（12-25 模擬：0.3 m/s 停到站穩 1.35 s、多走 4 cm）；True = 先照變化限制減速（2.1 s、13 cm）
        self.soft_stop = False
        self.want = (0.0, 0.0, 0.0)        # 策略要的速度（原始值）
        self.walk = False
        self.cur = [0.0, 0.0, 0.0]         # 限制之後，現在真的送給 policy 的速度

    def use(self, limits: Limits, slew=DEFAULT_SLEW) -> None:
        """換 policy 時呼叫。只清掉目前速度，不動 want／walk（進場中先送的指令要留著）。"""
        self.lim, self.slew = limits, tuple(float(x) for x in slew)
        self.cur = [0.0, 0.0, 0.0]

    def clear(self) -> None:
        self.want, self.walk, self.cur = (0.0, 0.0, 0.0), False, [0.0, 0.0, 0.0]

    def clamped(self) -> tuple:
        """want 夾進範圍後的 (vx, vy, wz)。"""
        L = self.lim
        vx, vy = _clip(self.want[0], L.vx_min, L.vx_max), _clip(self.want[1], -L.vy_max, L.vy_max)
        w = L.wz_forward if (vx or vy) else L.wz_inplace
        return vx, vy, _clip(self.want[2], -w, w)

    def step(self) -> Command:
        vx, vy, wz = self.clamped() if self.walk else (0.0, 0.0, 0.0)
        c, d, L = self.cur, self.dt, self.lim
        if not self.walk and not self.soft_stop:
            self.cur = [0.0, 0.0, 0.0]
            return Command(STAND)
        if (vx or vy) and not (c[0] or c[1]) and abs(c[2]) > L.wz_forward + 1e-9:
            vx = vy = 0.0                                  # 原地轉太快：先降旋轉（wz 的目標已經在前進範圍內）
        elif (c[0] or c[1]) and not (vx or vy):
            wz = _clip(wz, -L.wz_forward, L.wz_forward)    # 還在往前減速：旋轉先守前進的上限
        self.cur = [_toward(c[0], vx, self.slew[0] * d), _toward(c[1], vy, self.slew[1] * d),
                    _toward(c[2], wz, self.slew[2] * d)]
        vx, vy, wz = self.cur
        if not self.walk and not (vx or vy or wz):
            return Command(STAND)
        return Command(FORWARD if (vx or vy) else INPLACE, vx, vy, wz)
