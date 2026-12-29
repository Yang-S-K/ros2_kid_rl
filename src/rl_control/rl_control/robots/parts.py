"""小人型的部位 ↔ 馬達 ID。policy.yaml 的 joints、range_deg 用這裡的名稱。"""

from __future__ import annotations

PARTS = {"arms": range(1, 9), "waist": (9,), "legs": range(10, 22), "head": (22, 23), "body": range(1, 22), "all": range(1, 24)}
NAMES = (("手", PARTS["arms"]), ("腰", PARTS["waist"]), ("腿", PARTS["legs"]), ("頭", PARTS["head"]))
LEGS = frozenset(PARTS["legs"])
ALL = frozenset(PARTS["all"])


def to_ids(x) -> list:
    """"legs"、"legs+arms"、[1, 5, legs]、12 → 排好的馬達 ID。看不懂丟 ValueError。"""
    out = set()
    for k in x.split("+") if isinstance(x, str) else x if isinstance(x, (list, tuple)) else [x]:
        k = k.strip() if isinstance(k, str) else k
        if isinstance(k, str) and k in PARTS:
            out |= set(PARTS[k])
        elif isinstance(k, int) and not isinstance(k, bool) and k in ALL:
            out.add(k)
        else:
            raise ValueError(f"沒有 {k!r} 這個部位（可用：{'、'.join(PARTS)}，或馬達 ID 1～23）")
    return sorted(out)


def text(ids) -> str:
    """給人看的：[1, 2, 10…21] → 「手（1,2）、腿」。"""
    out = []
    for n, p in NAMES:
        mine = [i for i in p if i in ids]
        if mine:
            out.append(n if len(mine) == len(p) else f"{n}（{','.join(map(str, mine))}）")
    return "、".join(out) or "無"
