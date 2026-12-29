"""用跟實機同一份的狀態機、指令層、安全、轉接程式在 MuJoCo 跑（只能在有 kid_v2 的電腦上用）。

    cd ~/ros2_kid_rl/src/rl_control
    ~/microduck_rl/.venv/bin/python -m rl_control.tools.sim_run                 # 測 base，8 次
    ~/microduck_rl/.venv/bin/python -m rl_control.tools.sim_run sr/up_stair 4   # 測某個 policy，4 次
每次：開 → 每個方向走 5 秒、停下 → 關 → 再開、走路中直接關。第一次印出經過。
大量測試在 tools/sim_suite.py。

模擬本體用 kid_v2/scripts/sim2sim_v3.py 的 Sim（BAM 馬達、延遲、接觸，跟走路訓練的 sim2sim 相同，不改它），
只把裡面的 DeployV3 換成 Controller。跟走路那邊的 sim2sim 不同的地方：
  - 從 stand.ini 的站姿開始（腳底平貼、軀幹照站姿傾斜），不是從 policy 站姿開始
  - MOTION 時腿停在最後的目標，等於 motion 沒有動作
  - IMU 歸零由狀態機要求，當下可能有搖晃，跟實機一樣
  - 手、腰、頭停在訓練時的姿勢，policy 有控制它們時才照 policy 的目標動
沒有模擬的：馬達的 Profile Velocity、手臂和頭的真實站姿、加速度計的震動、ID 3 和 7（模型裡沒有接）。
"""

from __future__ import annotations

import os
import sys

for _k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ.setdefault(_k, "1")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.expanduser("~/isaac_projects/kid_v2/scripts/sysid"))
import load_sim as L  # noqa: E402  （會把 kid_v2/scripts 和 kid_rl_ws 的 rl_deploy 放進路徑）

from rl_control import loader, safety  # noqa: E402
from rl_control.adapters.base import Sensors  # noqa: E402
from rl_control.robots import kid_joints as jm  # noqa: E402
from rl_control.state_machine import Config, Controller  # noqa: E402

S = L.S
DT = S.CTRL_DT
# 手、腰、頭的刻度 → 模擬角度：q = 方向 × (刻度 − 零點) / TPR。方向來自 kid_rl/throw（ID 1、5 是推論，沒有實測）
UPPER = {1: ("LshouderJoint", 1, 3072), 2: ("LarmJoint", -1, 2048), 4: ("LhandJoint", 1, 2048), 5: ("RshouderJoint", 1, 1024),
         6: ("RarmJoint", -1, 2048), 8: ("RhandJoint", 1, 2048), 9: ("WaistJoint", 1, 2048), 22: ("NeckJoint", 1, 2048),
         23: ("HeadJoint", 1, 2048)}


class Fell(Exception):
    pass


class SimRobot:
    """一台模擬機器人＋一個 Controller。go(秒數) 往前跑，倒了丟 Fell。"""

    def __init__(self, seed=0, vin=15.4, bias_deg=1.5, cfg: Config = None, verbose=False, root=loader.STRATEGY_DIR, tag="rlctl"):
        first = loader.load("base", root=root)
        make = S.Sim

        def seeded(a):
            a.zero_bias_deg, a.seed = bias_deg, seed
            return make(a)
        S.Sim = seeded
        try:
            self.sim = L.make_sim(f"{tag}_{os.getpid()}", vin, os.path.join(first.folder, "model.npz"),
                                  os.path.join(first.folder, "ref_gait.npz"))
        finally:
            S.Sim = make
        self.t, self.verbose, self.logs = 0.0, verbose, []
        self.c = Controller(loader.PolicyStore(root=root), cfg or Config(), log=self._log)
        lim = lambda n: self.sim.m.jnt_range[mujoco.mj_name2id(self.sim.m, mujoco.mjtObj.mjOBJ_JOINT, n)]  # noqa: E731
        self.up_idx = {i: (S.UPPER.index(n), sg, z, lim(n)) for i, (n, sg, z) in UPPER.items() if n in S.UPPER}
        self.up = {i: float(v) for i, v in jm.read_stand_ini(ids=jm.ALL_STAND_IDS).items() if i not in jm.LEG_IDS}
        self.up.update({i: z + sg * jm.TPR * self.sim.up_def[k] for i, (k, sg, z, _) in self.up_idx.items()})   # 手、腰、頭現在的刻度
        self.imu_ok = self.motor_ok = self.torque = True
        self.freeze = False                      # 馬達讀值卡住
        self.gyro_add = np.zeros(3)              # 加在陀螺上的假轉動（°/s，感測器座標）：漂移、被轉動
        self.s = Sensors()
        self.max_tilt = 0.0                      # policy 控制時，相對 policy 站姿的最大傾角
        self.strict = False                      # True = policy 自己停掉就丟 RuntimeError
        self.sim.dep = self                      # Sim.control_step() 會呼叫 self.dep.step(...)
        self._start_pose()

    def _log(self, level, msg):
        self.logs.append((round(self.t, 2), level, msg))
        if self.verbose:
            print(f"  [{self.t:6.2f} s] {'⚠️ ' if level == 'warn' else ''}{msg}", flush=True)

    def _start_pose(self):
        """腿放到 stand.ini，軀幹轉到兩腳底平貼，腳底貼地。"""
        x, m, d = self.sim, self.sim.m, self.sim.d
        self.hold = {k: float(v) for k, v in jm.read_stand_ini(ids=jm.LEG_IDS).items()}
        q = np.array([jm.tick_to_q(i, self.hold[i]) for i in x.ids])
        x.target_true = q - x.bias               # 有零點偏差時，實際會到「目標 − 偏差」
        d.qpos[:7] = [0, 0, 1, 1, 0, 0, 0]
        d.qpos[x.leg_q] = x.target_true
        mujoco.mj_forward(m, d)
        n = np.mean([d.xmat[f].reshape(3, 3) @ [0, 0, 1.0] for f in x.feet], axis=0)                # 兩腳底法向在世界
        n /= np.linalg.norm(n)
        ax = np.cross(n, [0, 0, 1.0])
        s = np.linalg.norm(ax)
        if s > 1e-9:
            mujoco.mju_axisAngle2Quat(d.qpos[3:7], ax / s, float(np.arctan2(s, n[2])))
        mujoco.mj_forward(m, d)
        low = min(x._lowest(g) for g in range(m.ngeom) if m.geom_contype[g] and g != x.floor)
        d.qpos[2] += 0.0005 - low
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        x.tau_c = np.zeros(m.nv)
        x.cmd_latest = x.target_true.copy()
        x.hist_cmd = np.tile(x.target_true, (S.HIST, 1))
        x.read_quat, x.read_gyro = x.sensor_quat(), x.sensor_gyro()
        x.hist_imu = [(x.read_quat, x.read_gyro)] * S.HIST
        x.snap()

    # Sim.control_step() 呼叫的：感測資料 → Controller → 腿的目標
    def step(self, *, pos_ticks, vel_raw, quat_wxyz, gyr_dps):
        s, x = self.s, self.sim
        s.now = self.t
        if self.motor_ok:
            s.t_pos = self.t
            s.torque = {i: self.torque for i in (*x.ids, *self.up)}
            if not self.freeze:
                s.pos = {i: round(v) for i, v in {**pos_ticks, **self.up}.items()}
                s.vel = {**{i: 0 for i in self.up}, **{i: round(v) for i, v in vel_raw.items()}}
        else:
            s.torque = {}
        if self.imu_ok:
            s.t_imu = self.t
            s.quat, s.gyr = tuple(quat_wxyz), tuple(np.asarray(gyr_dps) + self.gyro_add)
            s.acc = tuple(safety.quat_mat(x.read_quat).T @ [0, 0, 1.0])
        o = self.c.tick(s)
        if o.zero_imu and self.imu_ok:
            q = x.read_quat
            x.q0_inv = np.array([q[0], -q[1], -q[2], -q[3]])
        if o.goal is not None and self.motor_ok:
            self.hold = {i: float(o.goal[i]) for i in jm.LEG_IDS}
            for i, v in o.goal.items():
                if i in self.up:
                    self.up[i] = float(v)
                    self.set_upper(i, v)
        return self.hold, None, None

    def set_upper(self, i, tick):
        if i in self.up_idx:
            k, sg, z, lim = self.up_idx[i]
            self.sim.up_def[k] = np.clip(sg * (tick - z) / jm.TPR, *lim)

    @property
    def tilt(self) -> float:
        return float(np.degrees(np.arccos(np.clip(self.sim.d.xmat[self.sim.base].reshape(3, 3)[2, 2], -1, 1))))

    @property
    def yaw(self) -> float:
        R = self.sim.d.xmat[self.sim.base].reshape(3, 3)
        return float(np.arctan2(R[1, 0], R[0, 0]))

    def go(self, sec, until=None, each=None, fall_deg=45.0) -> bool:
        """跑 sec 秒；until() 成立就提早回 True；時間到還沒成立回 False。"""
        for _ in range(int(round(sec / DT))):
            if each:
                each(self)
            self.sim.control_step()
            self.t += DT
            if self.c.state == "POLICY":
                self.max_tilt = max(self.max_tilt, self.c.tilt_deg)
            if fall_deg and (self.tilt > fall_deg or self.sim.d.qpos[2] < 0.25):
                raise Fell(f"{self.t:.1f} s、{self.c.state}")
            if self.strict and self.c.fail:
                raise RuntimeError(f"{self.t:.1f} s：{self.c.fail}")
            if until and until():
                return True
        return until is None

    # 跟策略 API 同樣意思的捷徑
    def on(self, name="base", timeout=25.0) -> bool:
        self.c.policy_on(name)
        return self.go(timeout, self.c.ready)

    def off(self, timeout=20.0) -> bool:
        self.c.policy_off()
        return self.go(timeout, lambda: self.c.state == "MOTION")

    def walk(self, vx=0.0, vy=0.0, wz=0.0):
        self.c.set_velocity(vx, vy, wz)
        self.c.set_walk(True)


def seed_noise(r: SimRobot) -> None:
    """觀測雜訊，大小跟 sim2sim_v3 一樣（訓練 KID-V3 的值）。"""
    def noise(o):
        o = o.copy()
        for lo, hi, a in S.NOISE:
            o[lo:hi] += r.sim.rng.uniform(-a, a, hi - lo)
        return o
    for p in r.c.store.loaded.values():
        core = getattr(p.adapter, "core", None)
        if core is not None:
            core.obs_hook = noise


def trial(name: str, seed: int, show: bool = False) -> str:
    """開 → 每個方向走 5 秒、中間停下 → 關 → 再開走一次。回傳 "" = 過，不然是哪裡出問題。"""
    r = SimRobot(seed=seed, vin=(15.4, 14.4)[seed % 2], verbose=show)
    r.strict = True
    where = "進場"
    try:
        r.go(1)
        if not r.on(name):
            return f"進場：{r.c.fail or '逾時'}"
        seed_noise(r)
        L = r.c.pol.adapter.limits
        todo = [("原地踏步", (0, 0, 0))] + [(n, tuple(v)) for n, v in (
            ("前進", (L.vx_max * 0.7, 0, 0)), ("後退", (L.vx_min * 0.7, 0, 0)), ("往左", (0, L.vy_max, 0)), ("往右", (0, -L.vy_max, 0)),
            ("左轉", (0, 0, L.wz_inplace * 0.7)), ("右轉", (0, 0, -L.wz_inplace * 0.7)),
            ("邊走邊轉", (L.vx_max * 0.5, 0, L.wz_forward * 0.7)))]
        if not any((L.vx_max, L.vx_min, L.vy_max, L.wz_inplace, L.wz_forward)):
            todo = []                            # 不會走的 policy：只測站
        for where, v in todo:
            if where != "原地踏步" and not any(v):
                continue
            p, y = r.sim.d.qpos[:2].copy(), r.yaw
            r.max_tilt = 0.0
            r.walk(*v)
            r.go(5)
            r.c.set_walk(False)
            if not r.go(6, r.c.stable):
                return f"{where}：停下後 6 秒還沒站穩"
            if show:
                d = r.sim.d.qpos[:2] - p
                f, g = d @ [np.cos(y), np.sin(y)], d @ [-np.sin(y), np.cos(y)]
                print(f"{where:　<5} 指令 ({v[0]:+.2f}, {v[1]:+.2f}, {v[2]:+.2f}) → 前 {f:+.2f} m、左 {g:+.2f} m、"
                      f"轉 {np.degrees((r.yaw - y + np.pi) % (2 * np.pi) - np.pi):+.0f}°（±180 以內）、最大傾角 {r.max_tilt:.1f}°")
        where = "站 10 秒"
        r.go(10)
        where = "退場"
        if not r.off():
            return f"退場：{r.c.fail or '逾時'}"
        where = "第二次進場"
        if not r.on(name):
            return f"第二次進場：{r.c.fail or '逾時'}"
        where = "走路中直接關"
        r.walk(*(todo[1][1] if len(todo) > 1 else (0, 0, 0)))
        r.go(2)
        return "" if r.off() else f"走路中直接關：{r.c.fail or '逾時'}"
    except (Fell, RuntimeError) as e:
        return f"{where}：{'跌倒 ' if isinstance(e, Fell) else ''}{e}"


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "base"
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    try:
        loader.load(name)
    except loader.PolicyError as e:
        sys.exit(f"載入失敗：{e}")
    bad = []
    for k in range(n):
        why = trial(name, k, show=k == 0)
        bad += [why] if why else []
        print(f"第 {k + 1} 次：{'❌ ' + why if why else '✅ 過'}", flush=True)
    print(f"{name}：{n - len(bad)}/{n} 過。模擬過了不代表實機會過，上機照樣要扶著從慢速開始")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
