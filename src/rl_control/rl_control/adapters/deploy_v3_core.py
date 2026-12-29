"""2026-12-25 從 kid_rl_ws rl_deploy/deploy_v3.py 複製（md5 63156484eb1588f4bd9053e174bd4d11）。
2026-12-29 同步停下後重踏的修正（原版 md5 f7116dd83c14b881494062733239fed7）。原版 12-25 之後加的 LSTM 模型還沒搬過來。
跟原版的差別只有兩個新選項，預設都關，關掉時輸出跟原版一模一樣（test/test_core_same.py 會比）：
  hold_restart      每次從站立開始踏步，保持航向的參考設成目前航向（站著時的陀螺漂移、被轉動不會被「轉回來」）
  hold_err_max_deg  保持航向的誤差上限（°，0 = 不限）；實際轉得比指令慢時，誤差不會一直累積
實機測過後兩份合併成一份。以下是原版說明。

KID v3 部署核心（2026-12-18）：觀測組裝 + policy 推論 + 模式指令 + 動作換算。**只用 numpy，不依賴 ROS / torch。**

跟 deploy_core.py（48 維、舊 LSTM／第一階段模型）分開，舊檔不動。真機 v3 節點與
kid_v2/scripts/sim2sim_v3.py（MuJoCo）共用這一份 —— sim2sim 測到的就是上機的程式。

對應訓練（kid_v2，task KID-V3-GN-v0；數值核對自 run 的 params/env.yaml、agent.yaml）：
  觀測 49 維 = 角速度 3、重力 3、關節角 12（相對 v3 站姿）、關節速度 12、時鐘 sin/cos 2、模式 one-hot 3、
               ref (vx, wz) 2、上一步動作 12（夾過 ±3 的 policy 輸出）
  重力       IMU 的 QUAT 相對歸零姿態（policy 站姿時歸零）→ 映到模擬站姿的重力 GRAVITY_REF（同 deploy_core 的再參考）
  動作       a = clip(policy, ±3)；sm = 0.5·a + 0.5·a_prev（FIR，a_prev = 上一步夾過的 a）；
             目標 = v3 站姿 + 0.25·sm
  時鐘       φ += 0.02 / 0.6 每個控制步（模式不影響、站立也繼續轉）
  模式       0 站立／1 原地／2 前進；切到站立要等參考步態的雙支撐（兩腳擺動旗標都 < 0.5），其他立即切
  ref        站立 (0, 0)（訓練是 U(−1,1) 亂數，policy 學會不看）；原地 (0, wz)；前進 (vx, wz)
  保持航向   wz = wz_base + clip(K·wrap(ψ_ref − ψ), ±0.2)，ψ = 積分陀螺 z、ψ_ref 用 wz_base 積分（play_v2 --hold_heading 驗證過 K 1.0）

12-19 第二輪（KID-V3-W-v0）：觀測 50 維 = ref 變 (vx, wz, vy) 3 維（vy 接在 wz 後面），其他不變；
  模型是 49 還是 50 維看 policy npz 的 mean 長度，指令範圍跟著換（LIMITS）。參考表三維（多 Y_cm 軸）時擺動旗標三線性內插。
  切換修正：等雙支撐的那段**維持目前模式原本的指令**（之前會先把 ref 換成要求的值 → 「前進、vx 0」，訓練沒有這種狀態）。

輸入都是**感測器式**的量（刻度、Present Velocity 原始值、IMU 感測器座標的四元數與陀螺），
所以 DIR、刻度、IMU 安裝方向都會被測到。
"""

from __future__ import annotations

import math

import numpy as np

from ..robots import kid_joints as jm

# policy 輸出／觀測的關節順序（= Isaac Lab articulation 順序，params/env.yaml actions.joint_pos.joint_names）
JOINT_ORDER = [
    "Lhip_jointJoint", "Rhip_jointJoint", "LassJoint", "RassJoint",
    "LthightJoint", "RthightJoint", "LcalvesJoint", "RcalvesJoint",
    "LankleJoint", "RankleJoint", "Lsoles_of_feetJoint", "Rsoles_of_feetJoint",
]
# v3 站姿（kid_v2/kid_lab/robot/kid_cfg.py STAND_JOINT_POS_V3）。= ref_gait_sway.npz 的 q_stand。
# 12-18 起 DeployV3 改讀參考表 npz 的 q_stand（self.stand），不同站姿的模型只要換參考表；這份只當舊表的對照。
STAND_V3 = {
    "Lhip_jointJoint": 0.0, "Rhip_jointJoint": 0.0,
    "LassJoint": 0.0304, "RassJoint": 0.0304,
    "LthightJoint": -0.3648, "RthightJoint": -0.3648,
    "LcalvesJoint": 0.6963, "RcalvesJoint": 0.6963,
    "LankleJoint": -0.3315, "RankleJoint": -0.3315,
    "Lsoles_of_feetJoint": -0.0304, "Rsoles_of_feetJoint": -0.0304,
}
STAND, INPLACE, FORWARD = 0, 1, 2
MODE_NAMES = ("站立", "原地", "前進")
CTRL_DT = 0.02
PERIOD_S = 0.6             # 舊表沒有 meta 時的預設；實際週期看參考表（ref_period）
ACTION_SCALE = 0.25
ACTION_CLIP = 3.0          # agent.yaml clip_actions
SMOOTHING = 0.5            # env.yaml actions.joint_pos.smoothing（fir）
# 指令範圍（env.yaml commands.mode）：前進 vx 0～0.25、wz ±0.3；原地 wz ±0.45
VX_MAX, FWD_WZ_MAX, INPLACE_WZ_MAX = 0.25, 0.3, 0.45
# 12-19：觀測維度 → (vx 上限, 前進 wz, 原地 wz, vy)。50 維 = KID-V3-W-v0（env_cfg KidV3WEnvCfg）
LIMITS = {49: (0.25, 0.3, 0.45, 0.0), 50: (0.40, 0.47, 0.80, 0.10)}
HOLD_CLIP = 0.2
# 12-20：前進中直接要求站立 → 先原地踏這麼久（秒）再站。直接切會在停下那一步用單腳轉 6～20°（左右看停在哪隻腳），
# 原地 0.6 s（一個週期）就 ≤ 1.3°（sim2sim s1W／s2W_4495，WORKLOG 12-20）。0 = 關（照訓練直接切）。
STOP_SETTLE_S = 0.6
# 12-22：站立中被推 → 自動切原地踏步（訓練時站立被推 |Δv| > 0.15 就切，v2/mdp.py push_switch；部署端原本漏了這條）。
# 觸發：傾角 > ON_TILT 或 |ω_xy| > ON_W（= v2 cfg 的 "imu" 規則）；至少踏 HOLD 秒，且傾角 < OFF_TILT、雙支撐才回站立。
# GRACE：剛進站立這段時間不判斷（真機 t11～t13 停下來那 0.5 s 內 |ω_xy| 幾乎每次都超過 0.5，之後就安靜）。
PUSH_ON_TILT, PUSH_ON_W, PUSH_OFF_TILT, PUSH_HOLD_S, PUSH_GRACE_S = 5.0, 0.5, 3.0, 1.0, 0.5
# 12-23：安靜站立（quiet_stand）。policy 站著時節拍（φ）還在轉，會跟著輸出 3～5 Hz 的小動作，真機看起來一直晃。
# 站著而且平靜 QUIET_WAIT 秒後，送出去的關節目標改成低通（時間常數 QUIET_TAU）；|ω_xy| 或傾角一超過下面的值，
# 同一步就換回 policy 原本的輸出。只動送出的目標，policy 的觀測（含上一步動作）不變。
QUIET_WAIT_S, QUIET_TAU_S, QUIET_OFF_W, QUIET_OFF_TILT = 1.2, 0.5, 0.35, 4.0
# 12-23：提早偵測被推（push_early）。慢慢推時 |ω| 不大，要等傾角到 5° 才踏步（真機 t24 等了 0.4～1.1 s，感覺遲鈍）。
# 改看「傾角偏離平常站姿多少 ＋ LEAD 秒後會再歪多少」> EARLY_DEG。平常站姿 = 傾角的慢平均（TAU 秒，最多 ±CLIP°）。原本兩條規則照留。
# 12-29：停下後會自己重踏（真機 t30／t35／rl_control 06、07）：剛站住時平常站姿從 0 起算、身體也還在晃，0.5 s 一到就超過。
# → 提早偵測改成站住 EARLY_GRACE 秒後才看，這段時間的平均傾角當平常站姿的起點；門檻 2.5 → 3.5°（磁吸間隙模擬裡慢推也比較不倒）。
# 上面 5°／0.5 rad/s 兩條仍是站住 0.5 s 後就判斷。
EARLY_DEG, EARLY_LEAD_S, EARLY_TAU_S, EARLY_CLIP_DEG, EARLY_GRACE_S = 3.5, 0.15, 3.0, 2.5, 1.0
# 模擬 v3 站姿夾住、靜止時的 projected_gravity（MuJoCo sim2sim 12-18 量：前傾 0.48°）。⚠️ Isaac 還沒量，差 < 0.5°。
GRAVITY_REF = (-0.008, 0.0, -1.0)
# IMU 感測器座標 → base_link（calib --stage imu 實測 (+x, −y, −z)，deploy_core 同一份）
IMU_ROT = np.diag([1.0, -1.0, -1.0])
DEG2RAD = math.pi / 180.0


def quat_to_mat(q) -> np.ndarray:
    """(w, x, y, z) → 3×3。"""
    w, x, y, z = np.asarray(q, dtype=float) / max(float(np.linalg.norm(q)), 1e-12)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── policy（MLP 49-256-256-12 ReLU + 觀測正規化）──────────────────────────
class Policy:
    """npz 鍵：mean、std（正規化，eps 0.01 = rsl-rl EmpiricalNormalization）、W0 b0 W1 b1 W2 b2。
    由 rsl-rl checkpoint 轉出（sim2sim_v3.py export_npz）。確定性輸出 = MLP 的 mean。"""

    EPS = 1e-2

    def __init__(self, path: str):
        d = np.load(path)
        self.mean, self.std = d["mean"].astype(np.float64), d["std"].astype(np.float64)
        self.W = [(d[f"W{i}"].astype(np.float64), d[f"b{i}"].astype(np.float64)) for i in range(3)]

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        x = (np.asarray(obs, dtype=np.float64) - self.mean) / (self.std + self.EPS)
        for i, (W, b) in enumerate(self.W):
            x = W @ x + b
            if i < 2:
                x = np.maximum(x, 0.0)
        return x


# ── 參考步態的擺動旗標（只拿來判斷雙支撐；= kid_lab/tasks/v3/ref_gait.py 的 lookup）──────────
def ref_period(path: str) -> float:
    """12-20：步態週期（s）= 2 × 參考表 meta 的 period_ms（單步）。T 組 350 ms → 0.7 s；舊表 300 ms → 0.6 s。"""
    meta = str(np.load(path)["meta"])
    if "'period_ms': " not in meta:
        return PERIOD_S
    return 2.0 * float(meta.split("'period_ms': ")[1].split(",")[0]) / 1000.0


class RefSwing:
    def __init__(self, path: str, period_s: float | None = None):
        if period_s is None:
            period_s = ref_period(path)
        d = np.load(path)
        self.X = np.asarray(d["X_cm"], dtype=float)
        self.T = np.asarray(d["theta_deg"], dtype=float)
        self.has_y = "Y_cm" in d.files                          # 12-19 三維表
        self.Y = np.asarray(d["Y_cm"], dtype=float) if self.has_y else np.zeros(1)
        sw = np.asarray(d["swing"], dtype=float)
        self.swing = sw if self.has_y else sw[:, None]          # (nX, nY, nT, N, 2) [L, R]
        self.N = self.swing.shape[3]
        self.t_step = period_s / 2

    @staticmethod
    def _axis(grid, v):
        if len(grid) == 1:
            return 0, 0.0
        v = min(max(v, float(grid[0])), float(grid[-1]))
        i = int(np.clip(np.searchsorted(grid, v, side="right"), 1, len(grid) - 1)) - 1
        return i, (v - grid[i]) / (grid[i + 1] - grid[i])

    def lookup(self, vx: float, wz: float, phi: float, vy: float = 0.0) -> np.ndarray:
        xi, xw = self._axis(self.X, vx * self.t_step * 100.0)
        ti, tw = self._axis(self.T, math.degrees(wz * self.t_step))
        yi, yw = self._axis(self.Y, vy * self.t_step * 100.0)
        y1 = min(yi + 1, len(self.Y) - 1)
        p = (phi % 1.0) * self.N
        p0 = int(math.floor(p)) % self.N
        p1 = (p0 + 1) % self.N
        pw = p - math.floor(p)

        def bil_y(y, k):
            s = self.swing
            return ((s[xi, y, ti, k] * (1 - xw) + s[xi + 1, y, ti, k] * xw) * (1 - tw)
                    + (s[xi, y, ti + 1, k] * (1 - xw) + s[xi + 1, y, ti + 1, k] * xw) * tw)

        def bil(k):
            return bil_y(yi, k) * (1 - yw) + bil_y(y1, k) * yw

        return bil(p0) * (1 - pw) + bil(p1) * pw


def stand_from_ref(path: str) -> dict:
    """參考表 npz 的站姿（q_stand，joints 順序）→ {關節名: rad}。12-18：站姿跟參考表綁在一起（REAL_TEST_09 後改質心前移的表）。"""
    d = np.load(path)
    names = [str(j) for j in d["joints"]]
    if sorted(names) != sorted(JOINT_ORDER):
        raise ValueError(f"{path} 的 joints 跟 JOINT_ORDER 不同：{names}")
    return {n: float(v) for n, v in zip(names, d["q_stand"])}


# ── 部署核心 ──────────────────────────────────────────────────────────────
class DeployV3:
    def __init__(self, policy_npz: str, ref_gait_npz: str, *, hold_k: float = 0.0,
                 quantize_pos: bool = False, quantize_vel: bool = False, clamp_ticks: bool = False,
                 phi0: float = 0.0, stop_settle_s: float = STOP_SETTLE_S, push_switch: bool = False,
                 quiet_stand: bool = False, push_early: bool = False,
                 hold_restart: bool = False, hold_err_max_deg: float = 0.0):
        self.stop_settle_s = float(stop_settle_s)
        self.hold_restart = bool(hold_restart)
        self.hold_err_max = math.radians(float(hold_err_max_deg))
        self.push_switch = bool(push_switch)     # 12-22：站立被推自動切原地踏步（預設關 = 舊行為）
        self.push_early = bool(push_early)       # 12-23：慢推也提早踏步（預設關 = 舊行為；要 push_switch 開才有用）
        self.quiet_stand = bool(quiet_stand)     # 12-23：站立時低通關節目標（預設關 = 舊行為）
        self.policy = Policy(policy_npz)
        self.n_obs = int(self.policy.mean.shape[-1])
        if self.n_obs not in LIMITS:
            raise ValueError(f"policy 觀測 {self.n_obs} 維（只認得 49／50）")
        self.nref = 3 if self.n_obs == 50 else 2
        self.vx_max, self.fwd_wz_max, self.inp_wz_max, self.vy_max = LIMITS[self.n_obs]
        self.period_s = ref_period(ref_gait_npz)             # 12-20：週期跟參考表走（T 組 0.7 s）
        self.ref_swing = RefSwing(ref_gait_npz, self.period_s)
        # 12-22：vx 下限跟參考表走（W／T 表 X 從 0 開始 → 0，不後退；WB 表 X −6 cm → −0.20）
        self.vx_min = min(float(self.ref_swing.X[0]) / 100 / self.ref_swing.t_step, 0.0)
        if self.nref == 3 and not self.ref_swing.has_y:
            raise ValueError("50 維模型要配三維參考表（有 Y_cm）")
        # 12-23：表裡有 cmd_range 就照它（WB2：後退 0.30、原地 1.10）；舊表沒有 → 維持上面的值
        with np.load(ref_gait_npz) as _d:
            if "cmd_range" in _d.files:
                self.vx_min, self.vx_max, self.fwd_wz_max, self.inp_wz_max, self.vy_max = (float(v) for v in _d["cmd_range"])
            # 12-24：站姿軀幹前傾的表（WS）→ IMU 再轉回水平座標（= 訓練的 tasks/v2/level.py）。舊表沒有 trunk_pitch → 不變
            self.trunk_pitch = float(_d["trunk_pitch"]) if "trunk_pitch" in _d.files else 0.0
        c, s = math.cos(self.trunk_pitch), math.sin(self.trunk_pitch)
        self.imu_rot = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]) @ IMU_ROT if self.trunk_pitch else IMU_ROT
        self.stand = stand_from_ref(ref_gait_npz)
        self.ids = [jm.SIM_TO_ID[n] for n in JOINT_ORDER]
        # 偏差空間原點（刻度，浮點）= 模型的站姿（參考表 q_stand）。觀測與動作共用 → 機械零點誤差 δ 在觀測裡抵銷（joint_map 檔頭）
        self.ref_tick = {mid: jm.q_to_tick(mid, self.stand[jm.ID_TO_SIM[mid]]) for mid in self.ids}
        self.hold_k = hold_k
        self.quantize_pos, self.quantize_vel, self.clamp_ticks = quantize_pos, quantize_vel, clamp_ticks
        self.obs_hook = None      # sim2sim 用：obs → obs（加訓練的觀測雜訊）；真機不設
        self.g_ref = None
        self.reset(phi0)

    def reset(self, phi0: float = 0.0):
        """進 POLICY 時呼叫（重力參考另外設）。"""
        self.prev_a = np.zeros(12)
        self.phi = phi0 % 1.0
        self.mode, self.ref = STAND, np.zeros(self.nref)
        self.want = (STAND, 0.0, 0.0)
        self.want_vy = 0.0
        self.cmd = (0.0, 0.0, 0.0)       # 目前模式實際用的 (vx, wz, vy)；等切換時維持這個
        self.yaw = 0.0          # 航向 = 積分 base 角速度 z（跟舊節點一樣；QUAT 的 yaw 沒有磁力計校正）
        self.hold_ref = 0.0
        self.settle_left = 0.0  # 前進 → 站立 中間的原地踏剩幾秒（STOP_SETTLE_S）
        self.push_rec = False   # 被推恢復中（原地踏步）
        self.push_t = 0.0       # 恢復了幾秒
        self.stand_t = 0.0      # 連續站立幾秒（GRACE 用）
        self.lean_avg = np.zeros(2)     # 平常站姿的 (roll, pitch) 傾角°（push_early）
        self.n_push = 0         # 觸發次數
        self.push_info = (0.0, 0.0)   # 最近一次觸發時的 (傾角°, |ω_xy| rad/s)
        self.calm_t = 0.0       # 連續平靜站立幾秒（quiet_stand）
        self.quiet_sm = None    # 低通中的動作；None = 沒在用
        self.quiet_sum = np.zeros(12)   # 等待期間的動作總和（起始值 = 平均，換過去不會跳）
        self.n_clip = 0
        self.n_clamp = 0

    # ── 模式指令 ──────────────────────────────────────────────────────
    def request(self, mode: int, vx: float = 0.0, wz: float = 0.0, vy: float = 0.0):
        """外部要求（遙控／時間表）。實際切換在 step() 裡照訓練規則。指令夾進訓練範圍（看模型維度，LIMITS）。
        vy 只有 50 維模型、前進模式才有作用（12-19）。self.want 仍是 (模式, vx, wz) 三個（節點相容），vy 另存 want_vy。"""
        vy_ = 0.0
        if mode == FORWARD:
            vx, wz = min(max(vx, self.vx_min), self.vx_max), min(max(wz, -self.fwd_wz_max), self.fwd_wz_max)
            vy_ = min(max(vy, -self.vy_max), self.vy_max)
        elif mode == INPLACE:
            vx, wz = 0.0, min(max(wz, -self.inp_wz_max), self.inp_wz_max)
        else:
            vx, wz = 0.0, 0.0
        self.want = (int(mode), float(vx), float(wz))
        self.want_vy = float(vy_)

    def _ref_of(self, mode, vx, wz, vy=0.0):
        if mode == STAND:
            r = [0.0, 0.0, 0.0]
        else:
            fwd = mode == FORWARD
            r = [vx if fwd else 0.0, wz, vy if fwd else 0.0]
        return np.array(r[:self.nref])

    def double_support(self) -> bool:
        if self.mode == STAND:
            return True
        fwd = self.mode == FORWARD
        vx = self.ref[0] if fwd else 0.0
        vy = self.ref[2] if (fwd and self.nref == 3) else 0.0
        sw = self.ref_swing.lookup(vx, self.ref[1], self.phi, vy)
        return bool((sw < 0.5).all())

    def _push_check(self, tilt: float, wxy: float, lean=np.zeros(2), rate=np.zeros(2)):
        """站立中偵測被推。使用者要求走路／原地時不介入（那兩個模式本來就在踏步，直接照要求切）。
        lean、rate = (roll, pitch) 傾角° 與角速度°/s，只有 push_early 用。"""
        if not self.push_switch or self.want[0] != STAND:
            self.push_rec, self.stand_t = False, 0.0
            self.lean_avg = np.zeros(2)
            return
        if self.push_rec:
            self.push_t += CTRL_DT
            if self.push_t >= PUSH_HOLD_S and tilt < PUSH_OFF_TILT and self.double_support():
                self.push_rec, self.stand_t = False, 0.0
        elif self.mode == STAND:
            self.stand_t += CTRL_DT
            settled = self.stand_t > EARLY_GRACE_S + 1e-9
            early = (self.push_early and settled
                     and float(np.linalg.norm(lean - self.lean_avg + EARLY_LEAD_S * rate)) > EARLY_DEG)
            k = CTRL_DT / (EARLY_TAU_S if settled else self.stand_t)      # 寬限內 = 逐步平均（第一步直接等於當下），之後 = 慢平均
            self.lean_avg = np.clip(self.lean_avg + (lean - self.lean_avg) * k, -EARLY_CLIP_DEG, EARLY_CLIP_DEG)
            if self.stand_t > PUSH_GRACE_S and (tilt > PUSH_ON_TILT or wxy > PUSH_ON_W or early):
                self.push_rec, self.push_t = True, 0.0
                self.n_push += 1
                self.push_info = (tilt, wxy)
        else:
            self.stand_t = 0.0
            self.lean_avg = np.zeros(2)

    def _advance(self):
        """一個控制步：φ 前進 → 切模式（= ModeCommand._update_command 的順序）→ 保持航向。"""
        self.phi = (self.phi + CTRL_DT / self.period_s) % 1.0
        m, vx, wz = self.want
        if m == STAND and self.mode == FORWARD and self.stop_settle_s > 0:
            self.settle_left = self.stop_settle_s          # 前進直接要求站立 → 先原地（訓練有 前進⇄原地，隨時可切）
        if m == STAND and self.settle_left > 0:
            self.settle_left -= CTRL_DT
            m, vx, wz = INPLACE, 0.0, 0.0
        elif m != STAND:
            self.settle_left = 0.0
        if self.push_rec:                       # 12-22：被推恢復中 → 原地踏步、wz 0（同訓練）
            m, vx, wz = INPLACE, 0.0, 0.0
        if m != self.mode and (m != STAND or self.double_support()):
            if self.hold_restart and self.mode == STAND:
                self.hold_ref = self.yaw
            self.mode = m
        if m == self.mode:                      # 12-19：還在等雙支撐時，維持目前模式的指令（self.cmd 不更新）
            self.cmd = (vx, wz, self.want_vy)
        self.ref = self._ref_of(self.mode, *self.cmd)
        base_wz = self.ref[1]
        self.hold_ref = wrap(self.hold_ref + base_wz * CTRL_DT)
        if self.hold_err_max > 0:
            err = wrap(self.hold_ref - self.yaw)
            if abs(err) > self.hold_err_max:
                self.hold_ref = wrap(self.yaw + math.copysign(self.hold_err_max, err))
        if self.hold_k > 0 and self.mode != STAND:
            corr = min(max(self.hold_k * wrap(self.hold_ref - self.yaw), -HOLD_CLIP), HOLD_CLIP)
            # 修正後再夾回訓練範圍（12-18 節點冒煙：原地 0.3 ＋ 飽和修正 0.2 = 0.5 > 0.45，超出分佈）
            lim = self.fwd_wz_max if self.mode == FORWARD else self.inp_wz_max
            self.ref = self.ref.copy()
            self.ref[1] = min(max(base_wz + corr, -lim), lim)

    # ── 觀測 ──────────────────────────────────────────────────────────
    # ── 重力（真機 IMU 的 QUAT 是相對**歸零姿態**的，IMUService rel_mode）──────────
    def set_gravity_reference(self, g_ref=GRAVITY_REF) -> None:
        """歸零那一刻（policy 基準站姿、靜止）的 base 重力方向。

        跟 deploy_core 同一套「再參考」：不管真機站姿實際歪幾度，都映到**模擬**夾住站姿時的值，
        因為關節也是走相對站姿的偏差空間。真機節點另外拿加速度計比對、差太多就不進 policy。"""
        r = np.asarray(g_ref, dtype=float)
        self.g_ref = r / max(float(np.linalg.norm(r)), 1e-12)

    def gravity(self, quat_rel_wxyz) -> np.ndarray:
        """g_base(t) = R_mount · R_rel(t)ᵀ · R_mountᵀ · g_ref（R_rel = 感測器相對歸零姿態的旋轉）。"""
        if self.g_ref is None:
            raise RuntimeError("先呼叫 set_gravity_reference()")
        return self.imu_rot @ quat_to_mat(quat_rel_wxyz).T @ self.imu_rot.T @ self.g_ref

    def build_obs(self, *, pos_ticks: dict, vel_raw: dict, quat_wxyz, gyr_dps) -> np.ndarray:
        """quat_wxyz = IMU 相對歸零姿態的四元數（感測器座標）；gyr_dps = 感測器座標 deg/s。"""
        ang = self.imu_rot @ (np.asarray(gyr_dps, dtype=float) * DEG2RAD)
        grav = self.gravity(quat_wxyz)
        qp, qv = [], []
        for mid in self.ids:
            t = round(pos_ticks[mid]) if self.quantize_pos else pos_ticks[mid]
            qp.append(jm.tick_to_q(mid, t) - jm.tick_to_q(mid, self.ref_tick[mid]))
            r = round(vel_raw[mid]) if self.quantize_vel else vel_raw[mid]
            qv.append(jm.vel_raw_to_q_dot(mid, r))
        a = 2 * math.pi * self.phi
        onehot = np.zeros(3)
        onehot[self.mode] = 1.0
        obs = np.concatenate([ang, grav, qp, qv, [math.sin(a), math.cos(a)], onehot, self.ref, self.prev_a])
        assert obs.shape[0] == self.n_obs
        return obs

    def _quiet(self, sm: np.ndarray, tilt: float, wxy: float) -> np.ndarray:
        """平靜站立 → 回傳低通後的動作；其他情況原樣回傳（12-23）。"""
        if self.mode != STAND or self.want[0] != STAND or tilt > QUIET_OFF_TILT or wxy > QUIET_OFF_W:
            self.calm_t, self.quiet_sm = 0.0, None
            self.quiet_sum = np.zeros(12)
            return sm
        self.calm_t += CTRL_DT
        if self.quiet_sm is None:
            self.quiet_sum = self.quiet_sum + sm
            if self.calm_t < QUIET_WAIT_S - 1e-9:
                return sm
            self.quiet_sm = self.quiet_sum / round(self.calm_t / CTRL_DT)
        else:
            self.quiet_sm = self.quiet_sm + (sm - self.quiet_sm) * (CTRL_DT / QUIET_TAU_S)
        return self.quiet_sm

    # ── 一個控制步 ──────────────────────────────────────────────────────
    def step(self, *, pos_ticks, vel_raw, quat_wxyz, gyr_dps):
        """回傳 (目標刻度 {id: tick 浮點}, 觀測, 原始輸出)。"""
        self.yaw = wrap(self.yaw + float((self.imu_rot @ np.asarray(gyr_dps, dtype=float))[2]) * DEG2RAD * CTRL_DT)
        g, w = self.gravity(quat_wxyz), self.imu_rot @ np.asarray(gyr_dps, dtype=float)      # w：°/s
        tilt = math.degrees(math.acos(float(np.clip(np.dot(g, self.g_ref), -1.0, 1.0))))
        wxy = float(np.linalg.norm(w[:2])) * DEG2RAD
        if self.push_switch:
            self._push_check(tilt, wxy, np.degrees([self.g_ref[1] - g[1], g[0] - self.g_ref[0]]), w[:2])
        self._advance()
        obs = self.build_obs(pos_ticks=pos_ticks, vel_raw=vel_raw, quat_wxyz=quat_wxyz, gyr_dps=gyr_dps)
        if self.obs_hook is not None:
            obs = self.obs_hook(obs)
        raw = self.policy(obs)
        a = np.clip(raw, -ACTION_CLIP, ACTION_CLIP)
        self.n_clip += int((np.abs(raw) > ACTION_CLIP).sum())
        sm = SMOOTHING * a + (1.0 - SMOOTHING) * self.prev_a
        self.prev_a = a
        if self.quiet_stand:
            sm = self._quiet(sm, tilt, wxy)
        out = {}
        for i, mid in enumerate(self.ids):
            q = jm.tick_to_q(mid, self.ref_tick[mid]) + ACTION_SCALE * float(sm[i])
            tick = jm.q_to_tick(mid, q)
            if self.clamp_ticks:
                tick, was = jm.clamp_tick(mid, tick, self.ref_tick[mid])
                self.n_clamp += int(was)
            out[mid] = tick
        return out, obs, raw
