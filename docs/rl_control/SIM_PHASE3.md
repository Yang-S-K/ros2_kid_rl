# 階段 3 程式＋整套系統模擬（2026-12-25）

程式都在本機 `~/ros2_kid_rl`，**還沒上實機**。`~/ros2_kid` 沒有動。

## 改了什麼

| 檔案 | 內容 |
|---|---|
| `strategy/API.py` | `policyOn`、`waitPolicyReady`、`sendVelocity`、`policyOff`、`waitStand`、`isPolicyStable`、`self.policy_state`；`sendbodyAuto` 依有沒有 `policyOn` 決定送給誰；`sendSensorReset` 在 policy 開著時只歸零 yaw |
| `motionpackage.py` | policy 開著時擋腿、手照做；還腿時同步 `last_goals`、清掉 Undo；動作清單播放中發 `/package/MotionBusy` |
| `walking_node.py` | policy 開著時不開始走；改步態參數只記住、不動腿 |
| `switch.py` | policy 控制中不做硬體歸零 |
| `policy_node.py`、`state_machine.py` | 收 `/package/MotionBusy`；狀態多兩欄：`returned`、`leg_goal`（12-27 改成 `goal`，見最後一節）；`{"op":"list"}` → `/policy/list` |
| `strategy/rl_test/rl_test.py` | 測試策略，也是寫策略的範例。`ros2 run strategy rl_test` |
| `hurocup_interface/RLWalking.html` | RL 走路網頁：開關、走停、速度、狀態、電壓。空白鍵 = 停 |

跟原規劃不同的小地方：
- `/policy/cmd` 的發布者在第一次 `policyOn()` 才建立。很多策略的 node 名稱都叫 `API`，跟 launch 開的 `api` 同名，一開始就建立會判斷不出策略結束。
- 還腿時的 stand 由 `policy_node` 放在狀態裡給 motion，不是 motion 自己讀檔。洩力過就不送，只把記錄改成實際位置。
- 目標沒變的腿指令不算「在動腿」，所以 `waitStand()` 之後可以馬上再 `policyOn()`。

## 測試結果

| 測試 | 接什麼 | 結果 |
|---|---|---|
| `test_flow`、`test_core_same` | 純 Python | 56 過 |
| `test_node` | 假馬達 | 13 過，跟 `driver_node` 輸出相同 |
| `test_system`（新） | 假馬達＋真的 motionpackage、walking_node、API | 10 過 |
| 真的 motionpackage＋walking_node 分別接兩種 driver | 假馬達 | 走 4 秒腿目標變化都是 1453 次，範圍相同 |
| 網頁 | 假馬達＋rosbridge＋無頭 Chrome | 開、走、改速度、停、關、拒絕原因、斷線顯示都正確 |
| `sim_system rl_test` | **MuJoCo** | 4/4 從頭到尾完成 |
| `sim_system mix`（每次 5 輪開關，隨機速度、走路中動單手、有時直接關） | **MuJoCo** | 9/9 沒倒 |
| `sim_system push`（走路中從旁邊推倒） | **MuJoCo** | 2/2 停掉；倒著不能再進場；不會變成傳統步態 |

`sim_system` 是 policy_node、motionpackage、walking_node、switch、策略全部用真的程式，馬達和 IMU 是虛擬序列埠，後面接 MuJoCo。

## 特化 policy 的範例

說明文件：`~/ros2_kid_rl/src/rl_control/POLICY_GUIDE.md`（給項目負責人看的）。範例在 `strategy_example/Parameter/policy/`，模型都是 WB2 的複製：

| 範例 | 示範什麼 | `sim_run` | 整套系統 |
|---|---|---|---|
| `own_walk` | 從頭寫轉接程式 | 4/4 | 測試策略 1/1 |
| `patched_walk` | 繼承內建的，只加一點自己的（走路時前傾 1°） | 4/4 | 測試策略 1/1 |

走路中直接換 `base` → `own_walk` → `t_test` → `patched_walk` → `base`：1/1，沒倒（`sim_system.py switch`）。

## 舊策略相容（`test/compare_old.py`）

同一支策略、同樣的輸入，改版前（git HEAD，`driver_node`）和改版後（`policy_node`）各跑一次，比對送出的每一筆指令和馬達最後的目標。

| 策略 | 走到哪 | 結果 |
|---|---|---|
| `bb`、`ar`、`bm`、`wl`、`obs` | 走到球前、夾球姿勢、找框／射箭／平衡木走路／兩次舉起／閃障礙 | 指令、馬達目標全部相同 |
| `us` | 追球、停下、找障礙、踢球 | 指令全部相同；停下那一刻的腿差 0～30 刻度（舊版自己重跑，過程也會差） |
| `lc` | 走到板前、單步上板 | 相同，速度差 1～3 筆（舊版自己重跑也差 1 筆） |
| `mar2` | 找箭頭、右轉、直走 | 相同 |
| `sp` | 衝刺、減速、後退 | 修正後相同（見下面第 1 點） |

沒測：`rc`（要 ultralytics）、`mar` 的其他版本。假的影像輸入，不是真的相機。

## 長時間跑（`sim_system.py soak`，50 分鐘，seed 41）

- 172 輪「開 → 隨機走＋動手 → 關 → 全身動作」：0 倒，policy 沒有自己停掉。
- 記憶體：`policy_node` 66.8 → 73.5 MB，30 分鐘後不再增加（迴圈時間紀錄只留 30 分鐘）。其他程式增加不到 0.5 MB。
- 迴圈沒有變慢：每圈平均間隔全程 20.0 ms。前 30 分鐘 90000 圈只有 1 圈的工作超過 20 ms（21 ms）。
- 另外量 policy 連續開 15 分鐘：紀錄佔 69 MB，關掉存檔時迴圈最多晚 39 ms、共 3 圈。
- 這輪用的是修正下面兩個問題之前的程式；修正後跑過全部自動測試，沒有重跑 50 分鐘。電腦比 Jetson 快，時間和 CPU 不能直接套到機器人。

## 12-25 多做這些測試後找到的問題（都修了）

1. **舊策略會變慢一點**：API 多訂閱 `/policy/state`，`sp` 每圈只處理一個訊息，輪一圈從 0.48 秒變 0.52 秒。改成第一次 `policyOn()` 才訂閱，現在跟舊版一樣。
2. **啟動時可能漏掉一顆馬達**：掃描時那顆剛好沒回應，就整場不受控制，log 只有一行「沒找到」。模擬 60 次開機有 2 次。`driver_node` 也只問一次，一樣有這個弱點。`policy_node` 改成沒回應的再問兩次，還是沒有就印黃色警告。修完 12 次都正常，另外加了一個固定會漏的測試。

順便發現、沒有動：**`sp` 本來就反應慢**。同樣的原因，在這個測試裡 yaw 或球變了之後要約 0.4～0.9 秒才反應。每圈多呼叫幾次 `spin_once()` 就能改善，由負責人決定。

## 發現

- **傳統步態用預設參數，在模擬裡原地踏步約 2.5 秒就左右搖到倒**，跟 `policy_node` 無關（沒開 policy 也一樣）。模擬對傳統步態準不準不知道。所以 `rl_test` 預設跳過傳統步態，要測加 `old`，而且先在 Walking 網頁載入平常的參數。

## 模擬測不到的

真的 USB 讀寫時間、真的 IMU、綠地毯、關節間隙。（手的方向 12-26 真機確認：ID 1 變小、ID 5 變大 = 往前）

## 怎麼重跑

`test_node`、`test_system`、`sim_system` 都要先 source 編譯好的工作區；`sim_system` 只能在有 `kid_v2` 的電腦上跑。LAB（12-30 起）沒有下面這個問題，套件也裝好了，source 完可以直接跑；`soak` 不設 `SOAK_MIN` 會跑 50 分鐘。3060 的使用者套件是 numpy 2，跟系統的 cv2 不合，跑 `test_system`／`sim_system` 要設 `PYTHONNOUSERSITE=1`，再把 `dynamixel_sdk`、`serial` 加進 `PYTHONPATH`。

## 上機前要注意

- 小黑的 `switch.py` 跟複本只差 pitch／roll 正負號，**不能直接蓋過去**，要只套用這次的修改。
- 週一的 REAL_TEST_03 只測 driver，傳 `rl_control` 就好，不需要這次其他檔案。
- 這些檔案要另外寫 REAL_TEST_04 才上機。

## 12-27 加搖桿後重跑

- 新測試 4 個（`test_system.py` 的 `joy_*`，用假的搖桿讀數）：沒按 △ 不會動、進場中推著不會衝、六個方向到速度上限、放開／斷線／× 會停、接回來要先放回中間、定時前進、策略在走時誤碰沒影響、接手和交還、扭力／stand、搖桿程式結束會自動退場。
- 全部重跑：`test_node` 15、`test_system` 15、`test_flow`＋`core_same` 56，都過；`sim_system` `rl_test`、`mix` 各 1 次，過。
- 過程中 `test_repeat_is_ignored` 抓到一個改壞的地方：我一度讓重複的 `policyOn` 也會停下，已還原，改成只有換人時才停。
- 坑：`sim_system` 同時跑兩個要用**不同 seed**，domain 是用 seed 算的，一樣會互相干擾。
- **測不到**：真的搖桿按鍵對應（這台沒接搖桿）、藍牙走遠斷線。搖桿推著時藍牙突然斷，系統要多久才知道，沒有量過；這段時間會照原本的速度繼續走。

## 12-27 鎖照 policy 的 `joints` 決定

原因：原本固定鎖 12 顆腿，控制全身的 policy 開不起來（使用者提出）。規格在 `PLAN.md` 第 2 節。
- 新檔：`rl_control/robots/parts.py`（部位 ↔ ID，只有這一處）、測試用 `Parameter/policy/t_full/`。
- 狀態 `legs` → `ids`、`leg_goal` → `goal`。舊欄位拿掉了，所以 `rl_control`、`motionpackage`、`walking`、`API.py`、`RLWalking.html` 要一起更新。

| 測試 | 結果 |
|---|---|
| `base` 新舊程式同種子比對（`sim_run` 2 次） | 每個動作的位移、轉角完全相同 |
| `test_flow`＋`test_core_same` | 74 過（新加 18） |
| `test_node`、`test_system` | 16、17 個全過（新加：全身 policy、清單播放中不能開、頭也歸 policy） |
| 網頁（無頭 Chrome） | `base` 顯示「腿」、`t_full` 顯示「手、腰、腿」，來回切換正常 |
| `t_full` 模擬各方向走 | 7/8 過；1 次左轉停下後 6 秒還沒站穩，`base` 同種子一樣 |
| 小黑 stand：`base` → `t_test` → `t_full` → `base`，走路中直接換 | 6/6 過，換一次 8.4～13.3 秒（`logs/mujoco/20261227_joint_lock/`） |
| 整套系統 `sim_system.py`：`rl_test`（用 `t_full`）、`mix`、`switch` | 1/1、1/1、6/6（另有 1 次失敗，見下面） |

- 走路中換 policy 會超過 `waitPolicyReady()` 預設的 10 秒，策略要寫 `waitPolicyReady(25)`。
- 坑：`switch` 第一次出現「進場時 IMU 沒資料」。`base` 的站姿跟小白的 stand 只差 0.4°，模擬裡完全靜止，IMU 數值 0.2 秒沒變就被當成斷線。真的 IMU 有雜訊不會這樣，`sim_motors.py` 加了陀螺雜訊，之後都過。

## 12-28 手停在原地、不走路的動作、每台的 IMU 設定

- 自動測試全過：`test_flow`＋`test_core_same` 82、`test_node` 16、`test_system` 25。`base` 同種子新舊輸出相同。
- 新測試：關、換、倒了三種情況手的目標都不變；手夾著東西（目標比實際角度深）開 policy 不會鬆手；IMU 設定檔 7 種寫法。
- `t_hold` 模擬 4/4；整套 `sim_system hold` 2/3，沒過的那次是手抬著走完 `base` 站不穩（沒倒）。數據和原因在 `logs/mujoco/20261228_exit_hold/README.md`。
- 沒模擬的：手真的夾著東西的重量和力。
