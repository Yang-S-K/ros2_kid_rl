"""轉接程式的介面。每個 policy 用一支轉接程式，把「感測資料＋指令」變成「它控制的關節目標」。

policy_node 只認這個介面，中間怎麼組觀測、怎麼推論、要不要加補償，都由轉接程式自己決定。
自己寫的話：在 policy 資料夾放 adapter.py，裡面定義 class Adapter(BaseAdapter)，policy.yaml 寫 adapter: ./adapter.py。

規則：
  - 50 Hz，每圈呼叫一次 step()，要在幾 ms 內算完；裡面不要 print、不要存檔、不要 sleep。
  - 一定要會站立：指令是站立時，要能自己站著。
  - 角度限制、傾角、資料過期由共用層處理，轉接程式關不掉，也不用自己做。
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

STAND, INPLACE, FORWARD = 0, 1, 2          # 站立／原地踏步／前進（含左右移）
MODE_NAMES = ("站立", "原地", "前進")


@dataclass
class Limits:
    """速度範圍（m/s、rad/s）。沒有走路的 policy 全部填 0。"""
    vx_min: float = 0.0
    vx_max: float = 0.0
    vy_max: float = 0.0
    wz_forward: float = 0.0                # 前進中的旋轉上限
    wz_inplace: float = 0.0                # 原地踏步時的旋轉上限


@dataclass
class Sensors:
    """一圈的感測資料。時間都是同一個單調時鐘的秒數。"""
    now: float = 0.0
    pos: dict = field(default_factory=dict)      # 馬達 ID → 刻度（全部馬達；0.2 秒沒讀到的不在裡面）
    vel: dict = field(default_factory=dict)      # 馬達 ID → Present Velocity 原始值
    t_pos: float = -1e9                          # 上次把腿全部讀到的時間
    quat: tuple = (1.0, 0.0, 0.0, 0.0)           # (w, x, y, z)，相對歸零姿態，感測器座標
    gyr: tuple = (0.0, 0.0, 0.0)                 # °/s，感測器座標
    acc: tuple = (0.0, 0.0, 0.0)                 # 任意單位，只看方向，感測器座標
    t_imu: float = -1e9
    torque: dict = field(default_factory=dict)   # 馬達 ID → 扭力開（True）／關（False）；沒讀到就沒有


@dataclass
class Command:
    """指令層算好的指令（已夾範圍、已限制變化）。"""
    mode: int = STAND
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


class BaseAdapter:
    #: 這個 policy 控制哪些馬達，要跟 policy.yaml 的 joints 一樣
    ids: list = []
    #: policy 站姿 {馬達 ID: 刻度}，進場時會先移到這裡
    stance: dict = {}
    limits: Limits = Limits()

    def __init__(self, folder: str, model: str, params: dict):
        """folder：policy 資料夾；model：模型檔完整路徑；params：policy.yaml 的 params。"""

    def reset(self) -> None:
        """每次進場、開始控制前呼叫一次。清掉歷史、相位、補償的累積值。"""
        raise NotImplementedError

    def step(self, s: Sensors, cmd: Command) -> dict:
        """算一圈，回傳 {馬達 ID: 目標刻度}。"""
        raise NotImplementedError

    def is_stable(self) -> bool:
        """現在站穩了嗎。policyOff() 會等到它是 True 才退場，永遠不回 True 就退不了場。"""
        raise NotImplementedError

    def record(self) -> dict:
        """這一圈想存進紀錄檔的東西 {名稱: 數值或陣列}，每圈的名稱和大小要一樣。可以不寫。"""
        return {}

    def gravity_dev_deg(self, acc) -> float:
        """在 policy 站姿靜止時，加速度計量到的重力跟訓練時差幾度。太大就不進場。"""
        a = np.asarray(acc, dtype=float)
        n = float(np.linalg.norm(a))
        return float("nan") if n < 1e-6 else float(np.degrees(np.arccos(np.clip(abs(a[2]) / n, -1, 1))))
