# ros2_kid_rl：RL 走路整合進小人型

照平常 `ros2 launch usb_cam camera.launch.py` 開機器人，RL 走路、傳統走路、動作檔都在。策略用 `policyOn("base")` 就能改用 RL 走路，各項目也能放自己訓練的模型。

這是 `ros2_kid` 的測試複本，之後會合併回 `ros2_kid`。原本的系統說明在 [README_ros2_kid.md](README_ros2_kid.md)。

## 你要看哪些

| 你要做什麼 | 照順序看 |
|---|---|
| 只是要操作機器人 | 這頁的 1、2 節 |
| 寫比賽策略，想用 RL 走路 | 這頁的 1～3 節 → [RULES.md](src/rl_control/RULES.md) → 範例 [rl_test.py](src/strategy/strategy/rl_test/rl_test.py) |
| 訓練了自己的模型，想放進來用 | 上面那些 → [POLICY_GUIDE.md](src/rl_control/POLICY_GUIDE.md) → [範例資料夾](src/strategy/strategy/strategy_example/Parameter/policy) |
| 維護這套架構 | 全部 → [PLAN.md](docs/rl_control/PLAN.md) → 最新的實機測試 [REAL_TEST_08.md](docs/rl_control/REAL_TEST_08.md) |

**所有人都要知道：**

- 上機一定有人扶，旁邊放一支搖桿。**按 A（PS 手把是 ×）隨時停得下來。**
- 不要另外開 `driver_node`、舊的 RL 程式或 `joy_teleop`，會搶馬達。
- `stand.ini` 每台不同，不要複製到另一台。
- `base` 和 `rl_control` 不要自己改，先找維護人：楊舒凱（GitHub：Yang-S-K）。

## 1. 開機器人

兩台都已經裝好，位置是 `~/ros2_kid_rl`。新的機器人看第 5 節。

| | IP | ROS_DOMAIN_ID |
|---|---|---|
| 小白 | 192.168.1.58 | 58 |
| 小黑 | 192.168.1.59 | 59 |

下面是小白的指令，**小黑要把 58 都換成 59**。

**機器人，終端 1：主程式**
```bash
sudo jetson_clocks
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1
source ~/ros2_kid_rl/install/setup.bash
ros2 launch usb_cam camera.launch.py
```
要看到「共連接 23 顆馬達」和「policy_node 就緒」。`unset` 那行不能省，不然可能跑到舊的 `ros2_kid`。

**機器人，終端 2：網頁**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000
```

用同網路的電腦開 `http://192.168.1.58:8000/hurocup_interface/index.html`。

launch 的選項：

| 選項 | 作用 |
|---|---|
| `joy:=false` | 不開搖桿 |
| `driver:=classic` | 退回原本的 `driver_node`，沒有 RL |

## 2. 讓它走

**每次都要先做：** 動作頁（`MotionControlInterface.html`）開全部扭力 → 執行 stand → 放到地上站好，有人扶著。沒站在 stand 會開不起來。

### 網頁
開 `RLWalking.html`，選 `base` → 按 ON，約 4 秒站好 → 按 Start 開始走 → 用按鈕或鍵盤調速度。

| 鍵 | 作用 |
|---|---|
| W／S | 前後，每按一次 0.05 m/s |
| A／D | 左右，每按一次 0.05 m/s |
| Q／E | 左轉／右轉，每按一次 0.1 rad/s |
| R | 速度歸零（原地踏步） |
| 空白鍵 | 停下站著 |

結束按 OFF，腿會慢慢回 stand。

### 搖桿
launch 會一起開。**要先按 Y 才有控制權。**

| Xbox | PS | 作用 |
|---|---|---|
| Y | △ | 開 policy、拿到控制權 |
| 左搖桿／右搖桿 | 同左 | 前後左右／旋轉，放開就停 |
| A | × | 停，誰在控制都有效 |
| 十字上／下 | 同左 | 速度 25／50／75／100% |
| B | ○ | 自動前進 8 秒（0.20 m/s），再按就中斷 |
| X | □ | 關 policy，腿回 stand |

## 3. 在策略裡用

```python
self.policyOn("base")                   # 機器人要先站在 stand
if not self.waitPolicyReady():          # 約 4 秒，沒開成功會印原因
    return                              # 沒開成就不能往下做
self.sendVelocity(0.10, 0.0, 0.0)       # 前後 m/s、左右 m/s、旋轉 rad/s（前、左、左轉是正）
self.sendbodyAuto(1)                    # 開始走，走路中可以隨時改速度
...
self.sendbodyAuto(0)                    # 停下，policy 繼續平衡
self.policyOff()
if self.waitStand():                    # 腿回到 stand 才能做全身動作或傳統走路
    self.sendBodySector(5)
```

| 函式 | 作用 |
|---|---|
| `policyOn(名稱)` | 開 policy。已經開著別的會自動換過去，這時等待要寫 `waitPolicyReady(25)` |
| `waitPolicyReady()` | 等它站好，回 `True` 才能走 |
| `sendVelocity(vx, vy, wz)` | 設速度，超過範圍會自動夾住 |
| `sendbodyAuto(1／0)` | 走／停 |
| `isPolicyStable()` | 站穩了沒，要動手之前可以先看 |
| `waitPolicyDone()` | 投籃、抓東西這類不走路的 policy 用，等動作做完 |
| `policyOff()`、`waitStand()` | 關掉、等腿回到 stand |
| `policy_state` | 目前狀態。走路中每圈看 `policy_state.get("ready")`，變成 `False` 就是 policy 自己停了，原因在 `fail` |

- 沒呼叫 `policyOn()` 的策略跟以前完全一樣，不用改。
- policy 開著時腿歸它管，動作檔只有手、腰、頭會動。
- **策略卡住時，機器人會照最後的速度一直走。** 等任何東西都要設時間上限。

每個函式的完整說明寫在 [API.py](src/strategy/strategy/API.py) 的註解裡。

**跑範例**（主程式開著，機器人站在 stand，另開一個終端）：
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1
source ~/ros2_kid_rl/install/setup.bash
ros2 run strategy rl_test
```
每一步按 Enter 才會做。會踏步、前進、左轉、動手，前面要留 1.5 公尺以上。

## 4. 放自己的 policy

一個 policy 就是一個資料夾，放在自己的項目底下：
```
src/strategy/strategy/<項目>/Parameter/policy/<名稱>/
    policy.yaml     設定（一定要有）
    adapter.py      轉接程式：感測資料 → 模型 → 馬達目標
    model.npz       模型
```

例如 `sr/Parameter/policy/up_stair/`，策略裡寫 `policyOn("sr/up_stair")`。

1. 確認模型符合條件：50 Hz、控制 12 顆腿、速度給 0 時自己站得穩。
2. 從 [範例](src/strategy/strategy/strategy_example/Parameter/policy) 複製一份來改。跟 `base` 同一套訓練的，看 [base 的 policy.yaml](src/strategy/strategy/Parameter/policy/base/policy.yaml) 就好，不用寫程式。
3. `ros2 run rl_control check_policy sr/up_stair`，確認載得進去。
4. 在模擬跑過，再上機：先只站不走，再從 0.05 m/s 開始。

放好不用編譯，但要重開 `camera.launch.py`。完整條件和寫法在 [POLICY_GUIDE.md](src/rl_control/POLICY_GUIDE.md)。

## 5. 裝到新的機器人

機器人要先能正常跑 `ros2_kid`（ROS 2 Humble、馬達、IMU、相機都設定好）。**資料夾一定要放在 `~/ros2_kid_rl`**，使用者名稱要是 `iclab`，有些路徑是寫死的。

**已經有 `~/ros2_kid_rl` 的機器人不要重新 clone**，裡面有那台自己的站姿和動作檔。

```bash
git clone https://github.com/Yang-S-K/ros2_kid_rl.git ~/ros2_kid_rl
```

設定 IMU 正負號，每台裝法不同。跟小白同方向是 `1`，跟小黑同方向是 `-1`：
```bash
printf '[imu]\npitch_roll_sign = 1\n' > ~/kid_robot.ini
```

把這台自己的站姿、動作、相機設定從 `~/ros2_kid` 帶過來（`~/ros2_kid` 只讀不改），再編譯：
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
bash ~/ros2_kid_rl/docs/rl_control/test07/own_params.sh
cd ~/ros2_kid_rl && colcon build --symlink-install
source install/setup.bash && ros2 run rl_control check_policy base
```

- 第一次開之前，馬達電源先關 5 秒再開，讓增益回到出廠值。
- 開起來後扶著機器人往前傾，走路頁的 Pitch 正負要跟平常一樣。不一樣就改 `~/kid_robot.ini`。
- `base` 是照馬達的絕對刻度站的。馬達重裝後刻度歪了，要把刻度裝回原位，只改 `stand.ini` 沒有用。

## 6. 目前狀態（2026-12-29）

| | 狀態 |
|---|---|
| 小黑 | 12-28 全部測過（[REAL_TEST_06](docs/rl_control/REAL_TEST_06.md)），用的是較早的版本，還沒更新到這一版 |
| 小白 | 12-28 測過（[REAL_TEST_07](docs/rl_control/REAL_TEST_07.md)） |
| 停下後不再一直重踏 | 12-29 改好，**只在模擬測過，還沒上機**（[REAL_TEST_08](docs/rl_control/REAL_TEST_08.md)） |

已知問題：

- 停下後偶爾會自己再踏幾步，轉彎後或手抬著時比較常見。`waitStand()`、`waitPolicyReady()` 可能因此失敗，要再叫一次。
- 雙手往前伸直時走路，模擬裡會倒。
- 走路中換另一個 policy 要 8～14 秒。
- 有記憶的模型（LSTM）還不能用 `deploy_v3` 載入。

## 7. 資料夾

| 位置 | 內容 |
|---|---|
| `src/rl_control/` | 這套架構：`policy_node`（取代 `driver_node`）、搖桿、檢查工具、測試 |
| `src/strategy/strategy/API.py` | 策略用的函式 |
| `src/strategy/strategy/Parameter/policy/` | 共用的 `base`，還有測試用的 `t_test`、`t_full`、`t_hold` |
| `src/strategy/strategy/<項目>/` | 各項目的策略 |
| `hurocup_interface/RLWalking.html` | RL 走路網頁 |
| `docs/rl_control/` | 規劃、實機測試、模擬紀錄 |

`docs/rl_control/` 是工作紀錄，裡面的指令和路徑是照當時的電腦寫的，不要直接照跑。

**要改東西請找維護人，不要直接在 GitHub 上改。** 這個 repo 是從維護人的電腦整包匯出的，下次更新會蓋掉。
