"""模擬關節 ↔ Dynamixel 馬達的對應與單位換算。

2026-12-25 從 kid_rl_ws rl_deploy/joint_map.py 複製（md5 d79510be…），只改路徑：stand.ini 指到複本、
tick_offset.json 指到 rl_control/config、環境變數沿用。換算內容不要在這裡改，兩邊要一致。

這個檔案是「模擬」與「真機」之間唯一的翻譯層，所有魔術數字都集中在這裡。

── 刻度換算的依據 ──────────────────────────────────────────────────────

    tick  = ZERO[id] + DIR[id] × TPR × q          (q = 模擬關節角, rad)
    q     = DIR[id] × (tick − ZERO[id]) / TPR
    TPR   = 4096 / 2π = 651.8986 ticks/rad

`DIR` 直接取自原系統 `walking/Parameter.py` —— 那張表是傳統步態控制器在用
的、已經驗證過的方向表，不另外量。

`ZERO = 2048` 的驗證（2026-10-05）：拿使用者給的「理想站姿刻度」反推
「模擬關節角 = 0 對應哪個刻度」，六個 pitch/knee 關節**全部精確等於
2048.0**：

    ID 關節              理想刻度   q_sim      → zero
    12 LthightJoint        1716   −0.5093     2048.0
    13 LcalvesJoint        2684   +0.9756     2048.0
    14 LankleJoint         2366   −0.4878     2048.0
    18 RthightJoint        2380   −0.5093     2048.0
    19 RcalvesJoint        1412   +0.9756     2048.0
    20 RankleJoint         1730   −0.4878     2048.0

⚠️ 但這個驗證是**循環的** —— 那些理想刻度是使用者給的，而
   `STAND_JOINT_POS` 是從它們推導出來的，所以它只證明前後一致，沒有證明
   符合真機。真正的驗證是 `calib_node --stage pose`：下這些刻度，看機器人
   站起來的姿態對不對、IMU 的 pitch/roll 是否接近 0。

── 為什麼 policy 要用「偏差空間」──────────────────────────────────────

訓練時 `use_default_offset=True`，動作是相對 `STAND_JOINT_POS` 的偏移。
真機每顆馬達有機械零點誤差，所以部署時**觀測與動作共用同一個基準**：

    觀測  q_obs    = q_real − ref
    動作  q_target = ref + ACTION_SCALE × action

`ref` 從 `stand.ini` 讀（每次開機讀，誤差自動吸收），或用模擬的站姿。
哪一個才對要靠 `--stage pose` 的 IMU 讀數決定 —— 兩者的 FK 差異很大：

                       雙腳高度差  腳掌vs軀幹  站距      雙腳前後差
    模擬 STAND_JOINT_POS   +0.0 mm   1.2°     143.0 mm   −0.0 mm
    真機 stand.ini         −2.7 mm  16.8°     138.1 mm  −16.9 mm

腳掌相對軀幹差 17°。真機站著時腳掌必然平貼地面，所以要嘛軀幹真的傾
17°（那模擬站姿在真機上會翹腳），要嘛某個 DIR / URDF 轉軸跟假設不同。
**跑 policy 之前必須先用 IMU 分辨。**
"""

from __future__ import annotations

import configparser
import math
import os

# ──────────────────────────────────────────────────────────────────────────
# 常數
# ──────────────────────────────────────────────────────────────────────────

TPR = 4096.0 / (2.0 * math.pi)  # 651.8986 ticks/rad
TICK_ZERO = 2048  # 模擬關節角 0 對應的刻度（見檔頭的驗證與警告）

# Dynamixel Present Velocity 的單位是 0.229 rev/min。
# 原系統的 driver 把**原始暫存器值**放在 /joint_velocities 的 `velocity`
# 欄位（不是 position），沒有做單位換算。
VEL_RAW_TO_RADS = 0.229 * 2.0 * math.pi / 60.0  # = 0.0239808

# 訓練時的動作設定（從 6600 的 params/env.yaml 確認）
ACTION_SCALE = 0.25  # rad
USE_DEFAULT_OFFSET = True
CLIP_ACTION = 3.0  # 訓練時 clip_actions=None，這是**部署刻意加上**的保護

# 方向表：原本取自 walking/Parameter.py。
#
# 2026-12-14 小白實測修正 ID 11、15（左髖 roll、左踝 roll）：
#   扭力關、吊著，兩腳往外張、腳底保持水平，讀刻度變化（張開 − 直）：
#       11: −155   17: +242   15: −161   21: +232
#   URDF FK：兩腳髖 roll q 增加 = 外張（左腳 y +30 mm、右腳 −30 mm），踝 roll
#   q 減少 = 腳底回平。所以外張時模擬預期 11、17 刻度都增加（DIR +1）、15、21
#   都增加（DIR −1）。右腳符合，**左腳兩顆都相反** → 11: +1 → −1、15: −1 → +1。
#   舊表讓模擬站姿在真機上變成「一腳外張 7°、一腳內收 7°」（兩腿平行斜、
#   腳底仍平），側推時左腳的 roll 修正方向相反 → REAL_TEST_01 側推倒過 30°。
#   walking/Parameter.py 的舊表是給舊 IK 用的，那邊不動。
#
# 同日再修 ID 10（左髖偏擺）：兩腳腳尖往外轉（外八），刻度變化
#       10: 2154 → 1825（−329）   16: 2097 → 2286（+189）
#   URDF FK：Lhip_jointJoint +0.2 rad → 左腳底繞 z +11.5°（腳尖往左＝外）、
#   Rhip_jointJoint +0.2 → −11.5°（腳尖往右＝外）→ 外八時兩顆都應該增加。
#   右腳符合，左腳相反 → 10: +1 → −1。模擬站姿 q = 0 → 2048 不受影響（站立
#   幾乎看不出來），但 policy 對左髖偏擺的觀測和動作原本都是反的。
#   結論：左腳的 yaw / roll / 踝 roll 三顆都跟舊表相反；pitch 三顆（12/13/14）
#   跟 stand.ini、模擬站姿都一致（膝 2684 vs stand.ini 2655），沒問題。
DIR: dict[int, int] = {
    10: -1,  # L_HIP_YAW        （12-14 實測修正，原 +1）
    11: -1,  # L_HIP_ROLL       （12-14 實測修正，原 +1）
    12: 1,   # L_HIP_PITCH
    13: 1,   # L_KNEE
    14: -1,  # L_ANKLE_PITCH
    15: 1,   # L_ANKLE_ROLL     （12-14 實測修正，原 −1）
    16: 1,   # R_HIP_YAW        （12-14 實測確認）
    17: 1,   # R_HIP_ROLL
    18: -1,  # R_HIP_PITCH
    19: -1,  # R_KNEE
    20: 1,   # R_ANKLE_PITCH
    21: -1,  # R_ANKLE_ROLL
}

# 模擬的關節名 → 馬達 ID。
# 對應依據：README 的「ID 10–15：左腳 (HipYaw/HipRoll/HipPitch/Knee/
# AnklePitch/AnkleRoll)，16–21：右腳」，與 URDF 的關節鏈順序一致。
SIM_TO_ID: dict[str, int] = {
    "Lhip_jointJoint": 10,
    "LassJoint": 11,
    "LthightJoint": 12,
    "LcalvesJoint": 13,
    "LankleJoint": 14,
    "Lsoles_of_feetJoint": 15,
    "Rhip_jointJoint": 16,
    "RassJoint": 17,
    "RthightJoint": 18,
    "RcalvesJoint": 19,
    "RankleJoint": 20,
    "Rsoles_of_feetJoint": 21,
}
ID_TO_SIM = {v: k for k, v in SIM_TO_ID.items()}
LEG_IDS = sorted(SIM_TO_ID.values())

# 全身的馬達（stand.ini 的 motordata 有 21 個值，對應 ID 1..21；頭部 22/23
# 由 Head_Topic 另外控制）。
# ⚠️ 站姿要下**全部 21 個**，不是只有 12 個腿關節 —— 手臂也要到位、靠自己的
#    PD 夾住。這樣就不需要起原系統的 camera.launch.py（那支其實是「完整系統
#    launch」，會帶起未修補的 driver 跟同樣會發 /joint_commands 的
#    walking_node）。
ALL_STAND_IDS = list(range(1, 22))

# 模擬的站姿（robot_cfg.STAND_JOINT_POS，只取 12 個腿關節）。
# ⚠️ 這是**寫死的複本**。改模擬的站姿之後要手動同步，不然部署會用舊值。
#    calib_node --stage pose 會把兩邊印出來讓你核對。
SIM_STAND: dict[str, float] = {
    "Lhip_jointJoint": 0.0,
    "RassJoint": 0.1222,
    "LassJoint": 0.1222,
    "Rhip_jointJoint": 0.0,
    "LthightJoint": -0.5093,
    "RthightJoint": -0.5093,
    "LcalvesJoint": 0.9756,
    "RcalvesJoint": 0.9756,
    "LankleJoint": -0.4878,
    "RankleJoint": -0.4878,
    "Lsoles_of_feetJoint": -0.1222,
    "Rsoles_of_feetJoint": -0.1222,
}

# 安全行程（刻度）。踝 roll 照 sanitize_urdf 的 CLAMP_LIMITS ±0.30 rad。
ANKLE_ROLL_IDS = (15, 21)
ANKLE_ROLL_TICK_LIMIT = int(round(0.30 * TPR))  # ±196
SAFE_TICK_SPAN = 600  # 其餘關節：離參考姿態最多 ±600 ticks（≈ ±0.92 rad）


# ──────────────────────────────────────────────────────────────────────────
# 換算
# ──────────────────────────────────────────────────────────────────────────


# ──────────────────────────────────────────────────────────────────────────
# 機械零點校正表
# ──────────────────────────────────────────────────────────────────────────
#
# `TICK_ZERO = 2048` 假設馬達刻度 2048 正好對應 URDF 的關節角 0。真機不會剛好
# 如此（組裝、花鍵齒數、連桿加工誤差）。設真實零點在 `2048 + o`，角度誤差
# `δ = DIR·o/TPR`，則：
#
#   觀測  qp = tick_to_q(t) − tick_to_q(ref)
#            = (q_true + δ) − (q_ref_true + δ) = 真值   ← **δ 完全抵銷**
#   指令  下 q_to_tick(STAND_JOINT_POS) → 機器人實際到 STAND_JOINT_POS − δ
#
# 所以刻度不對齊**不影響 policy 收到的觀測**（它在偏差空間工作），而是讓
# **每一個下出去的姿態整體偏移 δ** —— 站姿如此，policy 走路時的每個目標也如此。
#
# 這就是 2026-11-09 實測「下模擬站姿時機身後傾 5.13°，模擬說應該是 1.89°」的來源：
# 12 個 δ 經過 FK 疊成 3.2° 的機身姿態差，而且腳底不平貼。
#
# ⚠️ **不要用「湊站姿」的方式反解 δ。** 站立能提供的約束（機身 roll/pitch、
#    兩腳底各 roll/pitch）最多 6 個，要解 12 個未知數 —— 欠定。從一組資料湊出來
#    的修正事後幾乎都是錯的（arm7 的 SIM2REAL_LESSONS 第 4 節踩過兩次：
#    「速度上限 0.66 rad/s」與「多 30 ms 延遲」都被第二組資料推翻）。
#    正確做法是**逐關節對實體基準量**（扭力關掉、用水平儀把連桿擺到幾何已知的
#    姿態、讀刻度），12 次一次性量測。
#
# 單位是 tick（1 tick = 1.534 mrad）。沒量之前全部 0 —— 行為與加這段之前完全相同。
# 路徑：從這個檔案往上兩層找 config/tick_offset.json，所以套件搬到哪都能用
# （2026-12-10 把 rl_deploy 從 ~/ros2_kid/src 搬到 ~/kid_rl_ws/src 時改的，
# 原本是硬寫絕對路徑）。colcon build 要加 --symlink-install，不然 __file__
# 會指到 install/ 底下、找不到 config/；真的要指定就設環境變數 KID_TICK_OFFSET。
_PKG_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TICK_OFFSET_PATH = os.environ.get(
    "KID_TICK_OFFSET", os.path.join(_PKG_ROOT, "config", "tick_offset.json")
)


def _tick_offset_candidates() -> list[str]:
    """校正表可能在的地方，依序試。

    ⚠️ 這裡刻意找兩個位置。_PKG_ROOT 是從 __file__ 推的：
    `--symlink-install` 下它指向原始碼樹（對的），但**沒有** symlink-install
    時它會指到 install/.../site-packages，底下沒有 config/ —— 校正表會
    「找不到 → 回傳全 0 → 行為正常但校正被靜默丟掉」。這是最難抓的那種錯，
    所以補上 ament share 目錄當第二個候選，而且找不到時會印警告。
    """
    out = [TICK_OFFSET_PATH]
    try:
        from ament_index_python.packages import get_package_share_directory

        out.append(
            os.path.join(get_package_share_directory("rl_control"), "config", "tick_offset.json")
        )
    except Exception:
        pass
    return out


def _load_tick_offset() -> dict[int, int]:
    """讀機械零點校正表 {motor_id: tick offset}。沒有檔案就全 0。"""
    import json

    cands = _tick_offset_candidates()
    for path in cands:
        if os.path.exists(path):
            with open(path) as f:
                tbl = {int(k): int(v) for k, v in json.load(f).items()}
            if tbl:
                print(f"[kid_joints] 讀到機械零點校正表 {path}：{len(tbl)} 顆")
            return tbl

    # 還沒量過校正表是正常狀態（全 0 = 跟加這段之前完全相同），不吵。
    # 但如果 config/ 根本不在預期位置，那是佈署錯誤，要講出來。
    if not os.path.isdir(os.path.join(_PKG_ROOT, "config")):
        print(
            "[joint_map] ⚠️ 找不到 config/ 目錄，看過："
            + " | ".join(cands)
            + "\n           colcon build 要加 --symlink-install，"
            "或設環境變數 KID_TICK_OFFSET 指到 tick_offset.json。"
            "\n           現在 TICK_OFFSET 全 0 —— 如果已經量過校正表，它被忽略了。"
        )
    return {}


TICK_OFFSET: dict[int, int] = _load_tick_offset()


def tick_to_q(mid: int, tick: float) -> float:
    """馬達刻度 → 模擬關節角 (rad)。"""
    return DIR[mid] * (tick - TICK_ZERO - TICK_OFFSET.get(mid, 0)) / TPR


def q_to_tick(mid: int, q: float) -> float:
    """模擬關節角 (rad) → 馬達刻度。"""
    return TICK_ZERO + TICK_OFFSET.get(mid, 0) + DIR[mid] * TPR * q


def vel_raw_to_q_dot(mid: int, raw: float) -> float:
    """Present Velocity 原始值 → 模擬關節角速度 (rad/s)。方向要乘 DIR。"""
    return DIR[mid] * raw * VEL_RAW_TO_RADS


# ──────────────────────────────────────────────────────────────────────────
# stand.ini
# ──────────────────────────────────────────────────────────────────────────

# 原系統的站姿檔。motionpackage 寫入、Stand 按鈕讀取的就是這一份。
#
# ⚠️ 這個路徑**故意**還指向 ~/ros2_kid —— rl_deploy 2026-12-10 搬成獨立
#    workspace，但站姿的唯一真相still在比賽系統那邊（現場用 Stand 按鈕調、
#    寫回這個檔）。rl_deploy 只讀不寫。所以這台機器上 ros2_kid 還是得存在，
#    只是不用 build 它。要換位置就設環境變數 KID_STAND_INI。
STAND_INI = os.path.expanduser(
    os.environ.get(
        "KID_STAND_INI", "~/ros2_kid_rl/src/strategy/strategy/Parameter/stand.ini"
    )
)

# stand.ini 的 section 結構（從 motionpackage.py 的 motionstate 對照）：
#   motionstate 1 → 偏移 / trim
#   motionstate 2 → 速度 (Profile Velocity)
#   motionstate 3 → **位置**（就是站姿刻度，21 個值對應 ID 1..21）
#   motionstate 4 → 加速度 (Profile Acceleration)
_MOTIONSTATE_POSITION = 3


def read_stand_ini(
    path: str = STAND_INI, ids: list[int] | None = None
) -> dict[int, int]:
    """讀 stand.ini 的站姿刻度，回傳 {motor_id: tick}。

    `ids` 預設是 12 個腿關節；要下完整站姿就傳 `ALL_STAND_IDS`。

    每次開機讀，所以手調過站姿之後不用改任何程式。
    找不到檔案或格式不符就丟例外 —— **不要默默退回預設值**，那會讓機器人
    用錯誤的基準跑 policy。
    """
    if not os.path.exists(path):
        raise FileNotFoundError(f"找不到站姿檔：{path}")
    cp = configparser.ConfigParser()
    cp.read(path)
    for sec in cp.sections():
        if cp[sec].getint("motionstate", -1) != _MOTIONSTATE_POSITION:
            continue
        data = [int(x) for x in cp[sec]["motordata"].split(",")]
        want = ids or LEG_IDS
        if len(data) < max(want):
            raise ValueError(
                f"{path} 的 motordata 只有 {len(data)} 個值，需要至少 {max(want)} 個"
            )
        return {mid: data[mid - 1] for mid in (ids or LEG_IDS)}
    raise ValueError(f"{path} 裡找不到 motionstate={_MOTIONSTATE_POSITION} 的段落")


def sim_stand_ticks() -> dict[int, int]:
    """模擬站姿換算出的刻度，{motor_id: tick}。"""
    return {mid: int(round(q_to_tick(mid, SIM_STAND[ID_TO_SIM[mid]]))) for mid in LEG_IDS}


# ──────────────────────────────────────────────────────────────────────────
# 安全檢查
# ──────────────────────────────────────────────────────────────────────────


def clamp_tick(mid: int, tick: float, ref_tick: float) -> tuple[int, bool]:
    """把目標刻度夾在安全範圍內。回傳 (夾過的刻度, 是否被夾)。

    兩層保護：
      1. 踝 roll 的絕對行程 ±196 ticks（對應 sanitize_urdf 的 ±0.30 rad）——
         真機的踝 roll 行程比 URDF 宣告的小，超過會打到機構。
      2. 其餘關節離參考姿態不超過 ±600 ticks —— 擋掉 policy 發瘋或觀測
         組錯時的大幅指令。
    """
    if mid in ANKLE_ROLL_IDS:
        lo, hi = TICK_ZERO - ANKLE_ROLL_TICK_LIMIT, TICK_ZERO + ANKLE_ROLL_TICK_LIMIT
    else:
        lo, hi = ref_tick - SAFE_TICK_SPAN, ref_tick + SAFE_TICK_SPAN
    t = min(max(tick, lo), hi)
    return int(round(t)), (abs(t - tick) > 0.5)
