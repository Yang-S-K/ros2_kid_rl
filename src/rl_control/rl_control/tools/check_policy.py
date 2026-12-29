"""檢查 policy 資料夾能不能載入。

    python3 -m rl_control.tools.check_policy            # 檢查共用的全部
    python3 -m rl_control.tools.check_policy base sr/up_stair
"""

from __future__ import annotations

import math
import sys
import time

from .. import loader
from ..robots import kid_joints as jm
from ..robots import parts


def main() -> None:
    names = sys.argv[1:] or loader.names_in("")
    if not names:
        print(f"{loader.STRATEGY_DIR}/Parameter/policy/ 底下沒有 policy")
    bad = 0
    for n in names:
        t0 = time.perf_counter()
        try:
            p = loader.load(n)
        except loader.PolicyError as e:
            print(f"❌ {e}")
            bad += 1
            continue
        L, st = p.adapter.limits, jm.read_stand_ini(ids=jm.LEG_IDS)
        d = {m: abs(p.adapter.stance[m] - st[m]) / jm.TPR * 180 / math.pi for m in jm.LEG_IDS}
        w = max(d, key=d.get)
        print(f"✅ {n}（載入 {(time.perf_counter() - t0) * 1000:.0f} ms）\n"
              f"   控制 {parts.text(p.ids)}{'；關的時候' + parts.text(p.hold) + '停在原地' if p.hold else ''}\n   前進 {L.vx_min:+.2f}～{L.vx_max:+.2f}、左右 ±{L.vy_max:.2f} m/s、旋轉 前進中 ±{L.wz_forward:.2f}／原地 ±{L.wz_inplace:.2f} rad/s\n"
              f"   每秒最多變化 {p.slew}\n   腿跟 stand.ini 最多差 {d[w]:.1f}°（ID {w}）")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
