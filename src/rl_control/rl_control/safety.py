"""共用的安全檢查。任何 policy 都不能關。只做判斷，要怎麼處理由 state_machine 決定。"""

from __future__ import annotations

import math

import numpy as np

from .robots import kid_joints as jm
from .robots import parts


def quat_mat(q) -> np.ndarray:
    w, x, y, z = np.asarray(q, dtype=float) / max(float(np.linalg.norm(q)), 1e-12)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat_angle_deg(q) -> float:
    """四元數的轉角。歸零之後應該接近 0，用來確認歸零有生效。"""
    n = float(np.linalg.norm(q))
    if n < 1e-6:
        return float("nan")
    return math.degrees(2 * math.acos(min(1.0, abs(float(q[0])) / n)))


def acc_tilt_deg(acc) -> float:
    """加速度計跟感測器 z 軸的夾角：MOTION 時（還沒歸零）粗略看有沒有站著。只在靜止時準。"""
    a = np.asarray(acc, dtype=float)
    n = float(np.linalg.norm(a))
    return float("nan") if n < 1e-6 else math.degrees(math.acos(float(np.clip(abs(a[2]) / n, 0, 1))))


class TiltMeter:
    """相對歸零姿態的傾角。重力方向用歸零時加速度計量到的，轉身之後才不會把安裝角、站姿前傾算成傾斜。"""

    def __init__(self):
        self.g0 = np.array([0.0, 0.0, 1.0])

    def set_reference(self, acc) -> None:
        a = np.asarray(acc, dtype=float)
        if np.linalg.norm(a) > 1e-6:
            self.g0 = a / np.linalg.norm(a)

    def deg(self, quat) -> float:
        if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-6:
            return float("nan")
        g = quat_mat(quat).T @ self.g0
        return math.degrees(math.acos(float(np.clip(np.dot(g, self.g0), -1.0, 1.0))))


class FrozenCheck:
    """目標有在動，馬達讀值卻連續幾圈完全一樣 = 讀到舊資料。

    只看「讀值不變」會誤判：安靜站立（A5）站穩後，12 顆的刻度本來就可以連續十幾圈不變（12-25 模擬發現）。"""

    MOVE_TICKS = 15                          # 目標要動超過這麼多（約 1.3°）才算有在動

    def __init__(self, cycles: int):
        self.cycles = int(cycles)
        self.reset()

    def reset(self) -> None:
        self.n, self.last, self.goal0 = 0, None, None

    def frozen(self, pos: dict, goal: dict, ids) -> bool:
        """goal：上一圈送出去的目標。"""
        sig = tuple(pos.get(m) for m in ids)
        if sig != self.last or self.goal0 is None:
            self.n, self.last, self.goal0 = 0, sig, dict(goal)
            return False
        self.n += 1
        return self.n >= self.cycles and max(abs(goal[m] - self.goal0[m]) for m in ids) > self.MOVE_TICKS


def clean_targets(ticks, ids, stance: dict, span: dict = None) -> tuple:
    """檢查並夾住 policy 的輸出 → ({ID: 整數刻度}, 夾了幾顆)。缺關節、多關節、不是正常數字就丟 ValueError。
    span：手、腰、頭離站姿最多幾刻度 {ID: 刻度}，沒寫的跟腿一樣（約 53°）。腿不能改。"""
    if set(ticks) != set(ids):
        raise ValueError(f"輸出的關節不對：少 {sorted(set(ids) - set(ticks))}、多 {sorted(set(ticks) - set(ids))}")
    out, n = {}, 0
    for m in ids:
        t = float(ticks[m])
        if not math.isfinite(t):
            raise ValueError(f"ID {m} 的目標不是正常數字（{t}）")
        if m in parts.LEGS:
            out[m], was = jm.clamp_tick(m, t, stance[m])
        else:
            r = (span or {}).get(m, jm.SAFE_TICK_SPAN)
            c = min(max(t, stance[m] - r, 0), stance[m] + r, 4095)
            out[m], was = int(round(c)), abs(c - t) > 0.5
        n += int(was)
    return out, n
