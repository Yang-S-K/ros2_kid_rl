"""rl_control 裡的 DeployV3 複本，新選項關掉時輸出要跟 kid_rl_ws 原版一模一樣。"""
import os
import sys

import numpy as np
import pytest

SRC = os.path.expanduser("~/kid_rl_ws/src/rl_deploy")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
if not os.path.isdir(SRC):
    pytest.skip("這台沒有 kid_rl_ws", allow_module_level=True)
sys.path.insert(0, SRC)
from rl_control.adapters import deploy_v3_core as new  # noqa: E402
from rl_deploy import deploy_v3 as old  # noqa: E402

M = os.path.join(SRC, "models")
PAIRS = [("kid_v3_s1WB2_7400.npz", "kid_v3_ref_gait_wb2.npz"), ("kid_v3_s1TR2_13491.npz", "kid_v3_ref_gait_t.npz"),
         ("kid_v3_s2WS_10398.npz", "kid_v3_ref_gait_ws.npz")]


@pytest.mark.parametrize("model,ref", PAIRS)
@pytest.mark.parametrize("on", [False, True])
def test_same(model, ref, on):
    kw = dict(hold_k=1.0, push_switch=on, push_early=on, quiet_stand=on)
    a, b = (c.DeployV3(os.path.join(M, model), os.path.join(M, ref), **kw) for c in (old, new))
    a.set_gravity_reference(), b.set_gravity_reference()
    r = np.random.default_rng(0)
    seen = set()
    for k in range(4000):
        if k % 60 == 0:
            q = (int(r.integers(0, 3)), r.uniform(-.4, .5), r.uniform(-1.2, 1.2), r.uniform(-.15, .15))
            a.request(*q), b.request(*q)
        big = 0.1 if (k // 200) % 3 == 0 else 0.01
        s = dict(pos_ticks={m: a.ref_tick[m] + r.normal(0, 30) for m in a.ids}, vel_raw={m: r.normal(0, 30) for m in a.ids},
                 quat_wxyz=np.array([1, *r.normal(0, big, 3)]), gyr_dps=r.normal(0, 200 * big, 3))
        ta, oa, ra = a.step(**s)
        tb, ob, rb = b.step(**s)
        assert ta == tb and np.array_equal(oa, ob) and np.array_equal(ra, rb)
        seen.add((a.mode, a.push_rec))
    assert len(seen) >= 3
