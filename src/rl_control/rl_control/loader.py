"""讀 policy 資料夾、檢查、載入。不過就丟 PolicyError，訊息寫清楚哪裡錯。

名稱 → 資料夾：  base → <策略>/Parameter/policy/base/      sr/up_stair → <策略>/sr/Parameter/policy/up_stair/
"""

from __future__ import annotations

import importlib.util
import math
import os
import re
import threading
from dataclasses import dataclass, field

import yaml

from . import command, safety
from .adapters.base import BaseAdapter, Command, Sensors
from .robots import kid_joints as jm
from .robots import parts

STRATEGY_DIR = os.path.expanduser(os.environ.get("KID_STRATEGY_DIR", "~/ros2_kid_rl/src/strategy/strategy"))
BUILTIN = ("deploy_v3",)
KEYS = {"robot", "adapter", "model", "joints", "command_slew", "params", "range_deg", "exit_hold"}
NAME = re.compile(r"^[A-Za-z0-9_\-]+(/[A-Za-z0-9_\-]+)?$")


class PolicyError(Exception):
    pass


@dataclass
class Policy:
    name: str
    folder: str
    adapter: BaseAdapter
    slew: tuple
    span: dict = field(default_factory=dict)     # 手、腰、頭離站姿最多幾刻度 {ID: 刻度}
    hold: frozenset = frozenset()                # 關的時候停在原地、不回 stand 的馬達

    def __post_init__(self):
        self.ids = sorted(self.adapter.ids)      # 這個 policy 控制哪些馬達


def folder_of(name: str, root: str = STRATEGY_DIR) -> str:
    if not NAME.match(name or ""):
        raise PolicyError(f"policy 名稱不對：{name!r}（例：base、sr/up_stair）")
    proj, _, leaf = name.rpartition("/")
    return os.path.join(root, proj, "Parameter", "policy", leaf) if proj else os.path.join(root, "Parameter", "policy", leaf)


def names_in(proj: str, root: str = STRATEGY_DIR) -> list:
    """某個項目（"" = 共用）底下的全部 policy 名稱。"""
    d = os.path.join(root, proj, "Parameter", "policy") if proj else os.path.join(root, "Parameter", "policy")
    if not os.path.isdir(d):
        return []
    return [f"{proj}/{x}" if proj else x for x in sorted(os.listdir(d)) if os.path.exists(os.path.join(d, x, "policy.yaml"))]


def all_names(root: str = STRATEGY_DIR) -> list:
    """全部 policy，共用的排前面。給網頁的選單用。"""
    return names_in("", root) + [n for p in sorted(os.listdir(root)) if NAME.match(p) for n in names_in(p, root)]


def _adapter_class(kind: str, folder: str):
    if kind in BUILTIN:
        return importlib.import_module(f"rl_control.adapters.{kind}").Adapter
    if not kind.startswith("./") or not kind.endswith(".py"):
        raise PolicyError(f"adapter 只能是 {BUILTIN} 或 ./xxx.py，現在是 {kind!r}")
    path = os.path.join(folder, kind)
    if not os.path.exists(path):
        raise PolicyError(f"找不到轉接程式 {path}")
    spec = importlib.util.spec_from_file_location("policy_adapter_" + re.sub(r"\W", "_", folder), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    if not hasattr(mod, "Adapter"):
        raise PolicyError(f"{path} 裡沒有 class Adapter")
    return mod.Adapter


def load(name: str, robot: str = "kid", root: str = STRATEGY_DIR) -> Policy:
    folder = folder_of(name, root)
    yml = os.path.join(folder, "policy.yaml")
    if not os.path.exists(yml):
        raise PolicyError(f"找不到 {yml}")
    try:
        with open(yml, encoding="utf-8") as f:
            c = yaml.safe_load(f)
        if not isinstance(c, dict):
            raise PolicyError("policy.yaml 是空的或格式不對")
        if set(c) - KEYS:
            raise PolicyError(f"policy.yaml 有不認得的欄位：{sorted(set(c) - KEYS)}")
        for k in ("robot", "adapter", "model"):
            if not c.get(k):
                raise PolicyError(f"policy.yaml 少了 {k}")
        if c["robot"] != robot:
            raise PolicyError(f"這是 {c['robot']} 的 policy，現在是 {robot}")
        ids = _ids("joints", c.get("joints", "legs"))
        if not parts.LEGS <= set(ids):
            raise PolicyError(f"joints 一定要包含 12 顆腿（policy 要自己站得住），現在是 {c['joints']!r}")
        span = _span(c.get("range_deg") or {}, ids)
        hold = _hold(c.get("exit_hold"), ids)
        model = os.path.join(folder, str(c["model"]))
        if not os.path.exists(model):
            raise PolicyError(f"找不到模型 {model}")
        slew = tuple(float(x) for x in c.get("command_slew") or command.DEFAULT_SLEW)
        if len(slew) != 3 or min(slew) <= 0:
            raise PolicyError(f"command_slew 要三個正數，現在是 {c.get('command_slew')}")
        ad = _adapter_class(str(c["adapter"]), folder)(folder, model, dict(c.get("params") or {}))
        _check(ad, ids, span)
        return Policy(name, folder, ad, slew, span, hold)
    except PolicyError as e:
        raise PolicyError(f"{name}：{e}") from None
    except Exception as e:                              # 別人寫的轉接程式什麼錯都可能，一律當載入失敗
        raise PolicyError(f"{name}：{type(e).__name__}：{e}") from e


def _ids(key: str, x) -> list:
    try:
        return parts.to_ids(x)
    except ValueError as e:
        raise PolicyError(f"{key}：{e}") from None


def _hold(x, ids) -> frozenset:
    """exit_hold: arms → 關的時候這些馬達停在最後的目標（手上拿著東西）。"""
    if x is None:
        return frozenset()
    mine = set(_ids("exit_hold", x))
    if parts.LEGS & mine:
        raise PolicyError("exit_hold 不能寫腿，腿一定要回 stand")
    if not mine <= set(ids):
        raise PolicyError(f"exit_hold 的 {x} 不在 joints 裡")
    return frozenset(mine)


def _span(d, ids) -> dict:
    """range_deg: {arms: 120, 9: 40} → {ID: 刻度}。"""
    out = {}
    if not isinstance(d, dict):
        raise PolicyError(f"range_deg 要寫成 {{部位: 度}}，現在是 {d!r}")
    for k, v in d.items():
        mine = _ids("range_deg", k)
        if parts.LEGS & set(mine):
            raise PolicyError("range_deg 不能放寬腿，只能寫手、腰、頭")
        if not set(mine) <= set(ids):
            raise PolicyError(f"range_deg 的 {k} 不在 joints 裡")
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0 < v <= 360:
            raise PolicyError(f"range_deg 的 {k} 要是 0～360 度，現在是 {v!r}")
        out.update({m: int(round(math.radians(v) * jm.TPR)) for m in mine})
    return out


def _check(ad, ids, span) -> None:
    """站姿在機構範圍內，而且站立跑一圈有正常輸出。"""
    if sorted(ad.ids) != ids:
        raise PolicyError(f"轉接程式的 ids 是 {sorted(ad.ids)}，跟 policy.yaml 的 joints（{ids}）不一樣")
    if set(ad.stance) != set(ad.ids):
        raise PolicyError("stance 要包含全部控制的關節")
    for m in jm.ANKLE_ROLL_IDS:
        if abs(ad.stance[m] - jm.TICK_ZERO) > jm.ANKLE_ROLL_TICK_LIMIT:
            raise PolicyError(f"站姿的踝 roll（ID {m}）超出機構行程")
    bad = [m for m in ids if not 0 <= ad.stance[m] <= 4095]
    if bad:
        raise PolicyError(f"站姿的刻度超出 0～4095：ID {bad}")
    ad.reset()
    s = Sensors(pos={m: float(t) for m, t in ad.stance.items()}, vel={m: 0.0 for m in ad.ids}, acc=(0.0, 0.0, 1.0))
    safety.clean_targets(ad.step(s, Command()), ad.ids, ad.stance, span)
    ad.is_stable()
    ad.reset()


class PolicyStore:
    """載好的 policy。第一次要某個項目的 policy 時，把那個項目的全部載入。

    background=True：在另一個執行緒載入，主迴圈不會卡住（實機用）；False：當場載入（模擬、測試用）。"""

    def __init__(self, robot="kid", root=STRATEGY_DIR, background=False):
        self.robot, self.root, self.background = robot, root, background
        self.loaded, self.errors, self._busy = {}, {}, None

    def _load_all(self, names) -> None:
        for n in names:
            try:
                self.loaded[n] = load(n, self.robot, self.root)
                self.errors.pop(n, None)
            except PolicyError as e:
                self.errors[n] = str(e)

    def request(self, name: str) -> None:
        if name in self.loaded or self._busy is not None:
            return
        self.errors.pop(name, None)
        try:
            folder_of(name, self.root)
        except PolicyError as e:
            self.errors[name] = str(e)
            return
        todo = [name] + [n for n in names_in(name.rpartition("/")[0], self.root) if n != name and n not in self.loaded]
        if self.background:
            self._busy = threading.Thread(target=self._load_all, args=(todo,), daemon=True)
            self._busy.start()
        else:
            self._load_all(todo)

    def poll(self, name: str):
        """→ (Policy 或 None, 錯誤訊息或 None)。兩個都是 None = 還在載入。"""
        if self._busy is not None and not self._busy.is_alive():
            self._busy = None
        if name in self.loaded:
            return self.loaded[name], None
        if self._busy is None:
            if name in self.errors:
                return None, self.errors[name]
            self.request(name)
            return self.poll(name) if not self.background else (None, None)
        return None, None
