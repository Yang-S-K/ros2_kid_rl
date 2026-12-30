# RL 走路整合架構規劃（小人型／大人型共用）

- 日期：2026-12-23，2026-12-25 更新
- 狀態：階段 0（小黑）和**階段 1（模擬）做完**，結果在 `SIM_PHASE1.md`。`policy_node` 寫好、用假馬達測過，**週一 12-28 上機**（`REAL_TEST_03.md`）。階段 3 的 API、`motionpackage`／`walking_node`／IMU 小改、網頁、測試策略也寫好，整套接 MuJoCo 跑過（`SIM_PHASE3.md`），還沒上實機
- 12-26 REAL_TEST_03（小黑）跑完：迴圈時間過（一般 99% 13.3 ms、固定最高速 10.9 ms，0 圈超過 20 ms），重開不洩力、斷電不自己動。拔 USB 沒做。`REAL_TEST_04.md`（開 RL）也跑完：進退場 8/8、網頁和 `rl_test` 正常、policy 開著時一整圈 99% 12.7 ms。拔 USB 發現 IMU 斷線後一直發舊資料、policy 不會停，**已在本機修好，還沒上機**（連同 `switch.py` 自動重連）。手的方向確認了：ID1 刻度變小、ID5 變大 = 往前。`REAL_TEST_05.md` 也過：IMU 斷線 0.23 秒停掉 policy、會自動重連；開 YOLO、CPU 沒固定時 policy 一整圈 99% 14.1 ms。**小黑的整合測試告一段落**，下一步等 REAL_TEST_28 選 `base`。
- **12-27 使用者定：** 兩台維持各自的 `stand.ini`（同步時不要蓋掉）；**先不併回 `ros2_kid`**，用複本 `ros2_kid_rl` 這包做完整測試。
- **12-27 搖桿包進 launch**：`rl_control/joy_node.py`＋`pad.py`，`camera.launch.py` 預設會開，不要就 `joy:=false`（`driver:=classic` 時也不開）。按 △ 才有控制權，× 隨時能停；別人重新開關 policy 就放掉控制權。速度上限用 `/policy/state` 新增的 `limits`，換模型不用改。`policy_node`：開 policy 的人（`src`）換了，就先停下，不照上一個人的速度走。假馬達＋模擬測過，上機照 `REAL_TEST_06.md`，**還沒上機**。
- **12-27 `base` 換成 s2WSF_11500**（走路訓練那邊選的，說明 `kid_rl/docs/FOR_RL_CONTROL_1227.md`；WB2 備份在 `policy_backup/WB2/`）。模擬重跑：手放下、站著動手、進退場、隨機指令、站 5 分鐘都 0 倒；手前伸走路仍沒過（等 WSF2）。新發現：停下後偶爾多踏幾次，4/128 次超過 5 秒才站穩（WB2 0/128），`policyOff()` 會因此取消 →【定】使用者同意 `stop_timeout_s` 5 → 12 秒、`waitStand` 預設 15 → 20 秒，已改。數字在 `logs/mujoco/20261227_*/README.md`。
- **12-27 鎖照 policy 的 `joints`**（第 2 節）：motion、walking、API、網頁、搖桿都改看狀態裡的 `ids`。結果在 `SIM_PHASE3.md` 最後。
- **12-28 `REAL_TEST_06.md` 小黑全過**：新模型＋搖桿＋網頁＋換 policy＋全身 policy＋API＋YOLO。policy 開著時迴圈 99% 12.6 ms，換 policy 約 8～9 秒。下一步：小白版。
- 12-28 RL 網頁（`hurocup_interface/RLWalking.html`）改成跟 Walking 頁同一個樣子：Tools 選單、Connected、綠字小框（policy、電壓）、Enter Address、Status／Walking／Policy 三個黑框、Forward 等按鈕（每按 X、Y 0.05 m/s，Theta 0.1 rad/s，照 policy 的 `limits` 夾住）。拿掉滑桿。鍵盤跟 Walking 頁同一組：W A S D Q E、R 歸零、空白鍵停（按住不會連加，跟 Walking 頁不同）。搖桿或策略給的速度只顯示在「目前」，不會改「設定」。頁面上不放說明文字；背景連上彩色、斷線紅色（跟其他頁一樣），Status 不顯示連線狀態。假馬達＋真瀏覽器按過全部按鈕；還沒上機。低電壓提醒：使用者決定不做。截圖在 `logs/web/20261228_rl_page/`。
- 12-28 腰 9 號增益：【使用者定】兩台都固定 P 380／D 500，policy 開或關都一樣（`config/kid.yaml` 的 `waist_pd`）。增益在馬達的 RAM，斷電會忘；`policy_node` 開機、USB 重連、馬達斷電再上電都會自動重寫，有變才寫。副作用：平常動作的腰也變軟，07 第 1 節要看；`driver:=classic` 不會設。要控制腰的 policy，訓練時腰要照 380／500。來源是 REAL_TEST_35 5b。`rl_test hold` 測手停在原地。還沒上機。
- **12-29 停下後重踏**：走路那邊改好 `deploy_v3.py`（md5 f7116dd8…），已同步 `deploy_v3_core.py`（8f403c09…）。82 項核心／流程、node 17、system 26 項全過；磁吸間隙模擬直走停下有重踏 46 → 1/64，轉彎後 32 → 17/32（剩下是 0.5 rad/s 那條）。上機寫在 `REAL_TEST_08.md`，還沒測。原版 12-25 之後加的 LSTM 模型支援還沒搬。
- 12-28 07 小白跑到 5-2 中斷：`rl_test` 等站穩寫死 5 秒，漏改；已改 15 秒，22:05 重跑全部完成。使用者說走路還是會卡，最可疑是停下後 `push_early` 誤觸發、重複踏步，見 07 的「結果」。使用者後來查到小白螺絲沒鎖緊、有刻度歪掉；修好後再走一次。重踏請走路那邊修 `deploy_v3.py` 的 `_push_check`，改好再同步。
- 12-28 `REAL_TEST_07.md`（小白）**已定稿**，工具在 `test07/`。唯讀看過小白：`ros2_kid` 跟本機只差避障（`obs.py`、`ddd.py`、`obsmap_sim.py` 和兩份 md，小白的 `obs.py` 是 12-24 18:09）和目前選的項目（小白是 `bb`）；YOLO 模型 md5 一樣、torch 2.3.0 CUDA 可用；switch.py 正負號是 1；搖桿是 Xbox。指令紀錄有 `dxl --set-pgain 380 --set-dgain 500 --ids legs`（`wl_ws` 那包），`policy_node` 只管腰、不會檢查腿的增益，所以 07 開主程式前先讓馬達斷電。`base` 仍用 WSF_11500：走路那邊 12-28 說兩顆差不多、綠地毯還沒比，先不換。
- **12-28 使用者定：** 維護人是使用者；不用另外拿真的比賽項目測，架構驗證用測試策略就夠；大人型之後再說，現在只定框架。
- **12-28 不走路的 policy**：跟全身 policy 一樣開和關，`sendbodyAuto(1)` 開始、新的 `waitPolicyDone()` 等做完；手上拿東西時 `policy.yaml` 寫 `exit_hold: arms`，關或換 policy 時手停在最後的目標、不回 stand。範例 `t_hold`。
- **12-28 「策略沒訊號就自動停」不做**：`wl` 有邊走邊 `time.sleep(14)` 的寫法，分不出是在等還是卡住，會誤停。改寫進規範，現場用搖桿 × 停。
- **12-28 IMU pitch／roll 正負號**改讀每台的 `~/kid_robot.ini`（小白 1、小黑 -1），`switch.py` 兩台可以同一份。**下次傳小黑前要先建這個檔。**
- 給大家的規範：`~/ros2_kid_rl/src/rl_control/RULES.md`（維護人 楊舒凱），做 policy 的說明 `POLICY_GUIDE.md`。
- **還沒做的**：小白修好後跑 08 → 合併回 `ros2_kid`（等使用者說）→ 開機自動固定 CPU 最高速（可有可無）。手抬著走路停下後，s2WSF 模擬有 5.5% 超過 12 秒站不穩，WSF2 只有 1/432（`logs/mujoco/20261228_exit_hold/`）。
- log 照 `kid_rl/docs/LOG_RULES.md`：電腦的放 `~/rl_control_logs/`、實機放 `real_logs/`（用 `tools/pull_robot.py` 拉、對 md5 才刪）、模擬放 `logs/mujoco/`。
- **12-29 整包放個人 GitHub（使用者同意）**：**公開** repo `Yang-S-K/ros2_kid_rl`（使用者定）；之後整合進 kid／adult 時才放共用帳號。用 `tools/publish_repo.py check｜commit "說明"｜push`，產生的資料夾是 `~/isaac_projects/ros2_kid_rl_repo`（不要直接改），首頁 README 的原稿是 `GITHUB_README.md`。不傳：安裝檔、WiFi 掃描檔、`git_sync.sh`、`snap/`（有人的照片）、舊 commit 紀錄；`hotspot_setup.rst` 的熱點密碼和同學的 email 匯出時換掉。匯出的那份在這台從頭編譯過、`base` 載得進。
- **12-29 `REAL_TEST_09.md` 小黑過**：更新到最新這包，停下 9 次都沒重踏（同一段紀錄用舊規則重算 7 次會踏 3 次）、`rl_test` 兩種都完成、迴圈 99% 13.0 ms。小黑現在是最新版；剩小白鎖好後跑 08。
- **12-30 換到新電腦 LAB（Ubuntu 24.04、Jazzy、Python 3.12）**：檢查結果在 `~/machine_migration/檢查回報/RL整合.md`。使用者同意後改了三個檔：`tools/pull_robot.py`（有任何一個檔對不上就全部不刪，用假 ssh 測過 5 種情況）、`test/sim_motors.py` 和 `test/sim_system.py`（不再寫死 Humble／Python 3.10）。套件裝好後（`dynamixel_sdk` 4.1.0、`websockets` 10.4）在 LAB 編譯、測試：核心和流程 82 項、`test_node`、`test_system` 都過；MuJoCo 整套 `rl_test`、`mix`、`soak`（只跑 0.8 分鐘、3 輪）各 1 次，都過、沒倒。**50 分鐘的長時間版還沒在 LAB 跑過**。測試程式另外改了兩處：`sim_motors.py` 要找得到系統的 pyserial；`test_node.py` 的 `test_policy_with_head` 先等 0.1 秒（警告每秒只印一次，Jazzy 上先後順序不同）。
- 標記：【定】已決定、【建議】還沒確認、【待定】需要決定

## 0. 先看這裡（一頁摘要）

**做什麼**：開一次 launch，RL 走路、傳統走路、motion 都在。策略自己選要用哪一種走路。

**怎麼用**：

| 想用 | 策略怎麼寫 |
|---|---|
| 傳統走路 | 跟現在完全一樣，不用改 |
| RL 走路 | `policyOn("base")` → `waitPolicyReady()` → `sendVelocity()` → `sendbodyAuto(1)` … `sendbodyAuto(0)` → `policyOff()` → `waitStand()` |
| 項目自己的 policy | 同上，名稱換成 `policyOn("sr/up_stair")` |

**誰控制腿**：policy 開著 → policy；沒開 → motion 或傳統走路。手、腰、頭一直是 motion 和策略。

**一個 policy ＝ 一個資料夾**，裡面的 `policy.yaml` 寫用哪個模型、哪支轉接程式。

**看哪一節**：
- 寫策略的人：第 3 節。
- 做 policy 的人：第 2 節「檔案放哪裡」、第 4 節、第 5 節。
- 實作架構的人：全部，重點是第 6、7 節。
- 想知道還有什麼沒決定：第 10 節。

## 1. 目標

現在 RL 的讀馬達、推論、寫馬達必須在同一圈完成，所以 RL 開著時不能另外開 `driver_node`（序列埠只能由一個程式使用）。
目標是照平常的方式使用機器人：

1. `ros2 launch usb_cam camera.launch.py` 開整個系統，RL 一起開好。
2. `ros2 run strategy <項目>` 跑比賽項目，用 API 或網頁控制走路。
3. 每個項目可以用共用的基礎走路 policy，也可以用負責人自己做的特化 policy。

順序【定】：小人型測試 → 大人型套用並正式比賽 → 帶著修正回到小人型正式比賽。

## 2. 架構

```
camera.launch.py
 ├ policy_node      取代 driver_node，唯一使用馬達序列埠的程式
 │   ├ 馬達層        大人型、小人型各一份
 │   ├ 狀態機        誰控制腿、進場、退場、安全防護
 │   └ policy 載入   基礎 policy ＋ 各項目的特化 policy
 ├ walking_node     傳統走路，照舊（小改：policy 開著時不走）
 ├ motionpackage    照舊，負責手、腰和固定動作（要小改，見第 7 節）
 ├ IMU、相機、影像、rosbridge   照舊
 └ 網頁              新增 RL Walking 頁
```

- 【定，取代「用 RL 時不開 walking_node」】`policy_node` 和 `walking_node` 一起開，每個項目自己選用 RL 或傳統走路，同一個項目裡也能混用（例如 RL 走過去、傳統步態上下板）。可行的原因：`walking_node` 只是把腿的目標發到 `/joint_commands`，不碰序列埠；沒在走、也沒改步態參數時不會送指令。
- 【定】`policy_node` 要保留 `driver_node` 原本的所有功能：`/joint_commands`、`/joint_states`、扭力、頭部、延遲監測、斷線重連。另外加讀電壓（投球要用）。
- 【建議】launch 加參數 `driver:=policy|classic`，只用來在測試期間退回原本的 `driver_node`。驗證完就可以拿掉。

### 誰控制哪些馬達

【定，12-27】鎖哪些馬達由 policy 自己宣告（`policy.yaml` 的 `joints`），不是固定鎖腿。

| 狀態 | policy 宣告的馬達 | 其他 |
|---|---|---|
| MOTION（開機預設） | motion 或傳統走路 | motion |
| 進場、退場 | policy_node | motion |
| POLICY | policy | motion |

| `joints` | 馬達 ID |
|---|---|
| `legs`（預設，`base` 用這個） | 10～21 |
| `arms`、`waist`、`head` | 1～8、9、22～23 |
| `body`、`all` | 1～21、1～23 |
| 組合 | `legs+arms`，或 `[legs, 1, 5]` |

- 一定要包含 12 顆腿：policy 要自己站得住。
- 進場時腿要在 stand，手、腰、頭從哪裡開始都可以，離站姿遠就慢慢移（每秒最多 30°）。退場時全部回 stand；頭沒有 stand，停在原地。
- 要控制手的 policy，手的動作清單還在播時不能開。
- 手的扭力被關掉 → 正常停下、回 stand；腿的扭力被關掉 → 立刻結束。手的馬達沒資料 → 停 policy、腿慢慢回 stand。
- 手、腰、頭離站姿最多約 53°，要更大寫 `range_deg: {arms: 120}`。腿不能放寬。
- 測試用 `t_full`：腿＝`base`，手由 policy 擺。

【定】沒宣告的馬達，`policy_node` 進場、走路、退場都不碰，停在 motion 最後給的目標。

### 檔案放哪裡【建議】

新增一個套件 `rl_control` 放程式；模型跟著策略的 `Parameter` 放。

```
ros2_kid_rl/src/
├ rl_control/                        ← 新套件，由架構負責人維護
│  ├ rl_control/
│  │  ├ policy_node.py               ROS 收發、50 Hz 迴圈，把下面幾個接起來
│  │  ├ state_machine.py             MOTION／進場／POLICY／退場
│  │  ├ command.py                   指令層：速度範圍、速度變化限制
│  │  ├ safety.py                    傾角、資料過期、角度限制
│  │  ├ loader.py                    讀 policy.yaml、檢查、載入
│  │  ├ adapters/                    轉接程式
│  │  │  ├ base.py                   介面：reset／step／is_stable
│  │  │  ├ deploy_v3.py              現在的 DeployV3
│  │  │  └ tools.py                  可重用的補償（保持航向等）
│  │  ├ robots/                      硬體層
│  │  │  ├ kid.py                    原 driver_node 功能 ＋ 現在 rl_deploy 的快速讀寫
│  │  │  └ adult.py                  之後再做
│  │  └ tools/
│  │     ├ check_policy.py           檢查一個 policy 資料夾能不能載入
│  │     └ sim_run.py                用同一份程式在 MuJoCo 跑
│  └ config/kid.yaml、adult.yaml     埠、馬達 ID、角度限制、安全門檻
├ strategy/strategy/
│  ├ API.py                          加 policyOn／policyOff／sendVelocity／waitPolicyReady／waitStand／isPolicyStable
│  ├ Parameter/
│  │  ├ stand.ini、29.ini            照舊
│  │  └ policy/base/                 ← 共用的基礎走路 policy
│  ├ <項目>/Parameter/policy/<名稱>/  ← 該項目的特化 policy，由項目負責人維護
│  └ rl_test/rl_test.py              測試策略
├ motionpackage/                     小改：policy 開著時擋腿、還腿時同步
├ usb_cam/launch/camera.launch.py    `driver_node` 換成 `policy_node`，IMU 改 50 Hz
├ motor_control/                     不改，退回用
├ walking/                           小改：policy 開著時不走
└ （hurocup_interface/）             加 RL Walking 頁
```

一個 policy 就是一個資料夾：

```
policy/base/
├ policy.yaml        設定（一定要有）
├ model.npz          模型
├ ref_gait.npz       參考步態表（DeployV3 才需要）
└ adapter.py         自己的轉接程式（用現成的就不用放）
```

```yaml
robot: kid
adapter: deploy_v3          # 用現成的；自己寫就填 ./adapter.py
model: model.npz
joints: legs                # 控制哪些馬達：legs、legs+arms、body、all…
command_slew: [0.4, 0.2, 1.2]   # vx, vy, wz 每秒最多變多少
params:                     # 交給轉接程式，補償沒寫就是關
  ref_gait: ref_gait.npz
  heading_k: 1.0            # A1
  stop_settle_s: 0.6        # A2
  push_switch: true         # A3
```

規則：
- 【建議，取代「先找目前項目再找共用」】名稱直接寫清楚：`policyOn("base")` 是共用的，`policyOn("sr/up_stair")` 是 `sr/Parameter/policy/up_stair/`。原因：`policy_node` 沒辦法可靠知道現在跑的是哪個項目（`sp`、`obs`、`ar` 是直接用 `API()`，不是繼承）。
- **名稱 → 資料夾 → `policy.yaml`**，不用另外維護一張對應表。要補東西的 policy，在同一個資料夾放 `adapter.py`，並在 `policy.yaml` 寫 `adapter: ./adapter.py`。它可以繼承 `DeployV3`，只改需要的部分。
- 模型跟 `.ini` 一樣直接從 `src` 讀，換模型不用 `colcon build`。
- `base` 啟動時載好；第一次 `policyOn("sr/...")` 時載入 `sr` 的全部 policy。只在 MOTION 狀態載入，走路中要換到沒載過的項目就拒絕。
- 只有 `policy_node.py` 碰 ROS；狀態機、指令層、安全、轉接程式都是純 Python，MuJoCo 和實機跑同一份。
- `/joint_commands`、`/joint_states` 照舊；policy 開關、速度、狀態用新 topic，見第 7 節「實作細節」。
- `DeployV3` 目前把動作比例、平滑、速度範圍等訓練約定寫死在程式裡，別人要共用前得移到設定檔。
- `kid_rl_ws` 的 `rl_deploy` 留著不動，繼續單獨測模型。`deploy_v3.py` 會有兩份，複製時記下 commit，實測成功後只留 `rl_control` 這份。
- 大人型用同一個 `rl_control`，只多 `robots/adult.py` 和 `adult.yaml`。

## 3. 走路流程與 API

### 為什麼把 policy 開關和走路開關分開【定】

`sendbodyAuto(1)` 一直以來的意思是「開始踏步」。如果改成「只進 policy 站立、不會走」，名稱和行為就對不上。
所以分成兩組：

| 要做的事 | 函式 | 說明 |
|---|---|---|
| **開 policy** | `policyOn("base")` | 選模型並進場，停在 policy 站立。取代原本討論的 `usePolicy()` |
| 等開好 | `waitPolicyReady()` | 成功回 `True`，失敗或逾時回 `False` |
| **開始走** | `sendbodyAuto(1)` | 意思不變：開始踏步 |
| 改速度 | `sendVelocity(vx, vy, wz)`【定：API 直接給速度】 | 新函式，單位 m/s、m/s、rad/s，跟 policy 一致。只改數值，全 0 是原地踏步 |
| **停止走** | `sendbodyAuto(0)` | 停止踏步，**policy 還開著**，由 policy 平衡站立。取代 `standByPolicy()` |
| **關 policy** | `policyOff()` | 停下，只有腿回 stand，之後腿交給 motion |
| 等腿回 stand | `waitStand()` | 成功回 `True`，失敗或逾時回 `False` |
| 看有沒有站穩 | `isPolicyStable()` | 停住後可能還在踏步（被推），要動手前可以先看 |

好處：
- `sendbodyAuto` 的意思不變。
- 停下後策略迴圈就算還在送速度，也不會自己又走起來，因為只有 `sendbodyAuto(1)` 會開始走。

**RL 和傳統走路怎麼分**：
- 有呼叫 `policyOn()` → `sendbodyAuto` 送給 policy，速度用 `sendVelocity`。這時舊的 `sendContinuousValue`、`sendBodyAutoCmd` 不生效並印警告。
- 沒有呼叫 `policyOn()` → 全部跟現在一樣，走傳統步態。`sendVelocity` 不生效並印警告。
- policy 自己停掉後（快跌倒等），在策略呼叫 `policyOff()` 之前，`sendbodyAuto(1)` 仍然只送給 policy，**不會自動改成傳統步態走起來**。
- 舊函式不能直接改吃 m/s：舊策略送的 2000 會被夾到最快速度衝出去。

### 準確流程

| 步驟 | 呼叫 | 腿的動作 | 約花時間（用現在的設定） |
|---|---|---|---|
| 1 | `policyOn("base")` | 檢查 → stand 移到 policy 站姿 → 確認站正 → policy 站立 | 4 s |
| 2 | `waitPolicyReady()` | 等步驟 1 | — |
| 3 | `sendVelocity(...)` | 只記住速度 | 立即 |
| 4 | `sendbodyAuto(1)` | 開始走；之後改速度直接生效 | 立即 |
| 5 | `sendbodyAuto(0)` | 踏完最後幾步，回 policy 站立 | 約 0.6～1 s，被推時更久 |
| 6 | `sendbodyAuto(1)` | 直接再走，不用重新進場 | 立即 |
| 7 | `policyOff()` | 停下 → 等站穩 → 關 policy → 只有腿回 stand | 站穩後約 3.6 s |
| 8 | `waitStand()` | 等步驟 7，之後 motion 才能動腿 | — |

```python
self.policyOn("base")
if not self.waitPolicyReady():
    return                                 # 沒開成功，不能照常往下做

self.sendVelocity(0.10, 0.0, 0.0)          # m/s、m/s、rad/s
self.sendbodyAuto(1)                       # 走
...
self.sendbodyAuto(0)                       # 停住，policy 仍在平衡
self.sendBodySector(只動手的動作)
...
self.policyOff()                           # 關 policy，腿回 stand
if not self.waitStand():
    return
self.sendBodySector(全身動作)
```

### 舉例：投籃【僅舉例，實際流程由負責人決定】

基礎 policy 走到球前 → `policyOff()` → motion 抓球 → `policyOn("base")` 退到五分線後 → `policyOff()` → motion 投籃，或 `policyOn("shoot")` 用投籃 policy。

### 邊界情況【建議】

1. `policyOn()` 時速度歸零，避免用到上一次的速度。
2. 沒開 policy 就呼叫 `sendbodyAuto(1)`：走傳統步態，跟現在一樣。
3. 進場中呼叫 `sendbodyAuto(1)`：先記住，進場完成才開始走。
4. 進場中呼叫 `policyOff()`：取消進場，腿回 stand。
5. 走路中直接 `policyOff()`：可以，會自己先停下。
6. 走路中 `policyOn("另一個")`：先停下站穩 → 回 stand → 新 policy 進場，停在新 policy 的站立。
7. 重複呼叫同一個狀態：忽略。
8. `waitPolicyReady()`、`waitStand()` 等待時，策略仍要能收到狀態。實作時要避免卡住 ROS 回呼。

### policy 開著時的動作【定】

不管是在走（`sendbodyAuto(1)`）還是停著（`sendbodyAuto(0)`），都可以呼叫 `sendBodySector`：**腿的部分擋下來，手的部分照做**。手動了之後 policy 撐不撐得住，由做 policy 的人負責。

做法【建議】：
- 逐顆馬達過濾，不是整個動作拒絕。動作檔每段都帶全部 21 顆馬達，只動手的動作裡腿也有資料（相對動作填 0），整個拒絕的話連只動手的動作都不能用。
- 動作裡的腿真的要動（相對值不是 0，或是絕對角度動作）時印警告，提醒漏了 `policyOff()`。
- 被擋下的腿目標不能寫進 motion 的記錄（`last_goals`），否則腿還給 motion 後，下一個相對動作會跳。

### 其他相關呼叫【建議】

| 呼叫 | RL 模式的行為 |
|---|---|
| `walking_mode` 1/2（上下板單步） | policy 開著時拒絕並警告；`policyOff()` 後照常用傳統步態 |
| `sendGaitParameter`、`sendPostureParameter` | 只影響傳統走路。policy 開著時照存，但不會動腿 |
| `sendBodySector`、網頁 Stand | 腿不屬於 motion 時，擋下腿、手照做（見上一節） |
| `sendSingleMotor`、`SingleAbsolutePosition` | 腿不屬於 motion 時，拒絕腿的 ID；手和腰可以 |
| `sendHeadMotor` | 不變 |
| `sendSensorReset` | policy 沒開：照舊做硬體歸零。policy 開著：只把策略看到的 yaw 歸零，不動硬體（見第 7 節） |
| 網頁走路按鈕 | 跟 API 用同一組指令，另外加 policy 開關 |

### 速度參考

舊步長不自動換算，這裡只供改寫策略時參考（單步 0.3 秒）：2000 ≈ 0.067 m/s、2500 ≈ 0.083 m/s、8° ≈ 0.47 rad/s。
策略裡的 `CORRECT_x/y/theta` 是補償舊步態的，換 RL 後要重調。

## 4. Policy 之間的過渡

- 【定】各 policy 的站姿可以不同，但每個 policy 一定要會站立。
- 【定】中間用 stand 過渡，不在走路中直接換。
- 每次進場都重新開始，所以**觀測不需要為了交接而多加項目**：上一步動作歸零、步態相位和航向重設、關節角用新 policy 自己的站姿計算。
- 預熱：可以做。有歷史觀測或 LSTM 的 policy，在移到新站姿的最後一段開始餵資料；單純 MLP 沒有記憶，不需要。

過渡時間主要是腿在移動（現在每次 3 秒），縮短的方法【建議】：
1. 測試把 3 秒降到 1～1.5 秒。
2. policy 換 policy 時直接從 A 站姿移到 B 站姿。這跟「經過 stand」的決定不同，**第一版不做**，嫌慢再討論。

## 5. 特化 policy 的規格

【定】由該項目負責人自己做。

【建議】放在 `<項目>/Parameter/policy/<名稱>/`，跟現有的項目參數放一起（格式見第 2 節）。網頁選項目時已經會切換參數資料夾，沿用同一個機制。每個 policy 交這些檔案：

1. 模型檔。
2. 設定檔，內容包含：
   - 控制哪些關節、關節順序
   - 站姿、動作比例、動作限制、平滑方式
   - 觀測項目、順序、單位、歷史長度
   - 步態週期、速度範圍（沒有就不填）
   - 重力參考
   - 用哪個轉接程式、開哪些補償和門檻
3. 轉接程式（可以不交，直接用現成的）。

共同要求【建議】：
- 固定 50 Hz，輸出目標角度。
- 會站立，能從 policy 站姿開始。
- 上機前先用同一份部署程式在 MuJoCo 跑過。
- 載入時做檢查，維度或關節不符就拒絕載入。

觀測格式【建議】：不強制統一，由下面的「轉接程式」負責組觀測。
【定】不是走路的 policy（例如投籃）：12-28 做好，見最上面。

### 不是訓練在 policy 裡的補償【建議】

依據：`~/isaac_projects/kid_rl/docs/DEPLOY_PATCHES.md`（下面 A1～A5、B、C、D 的編號都來自那份）。

原則：**補償跟著 policy 走，不放進共用的 `policy_node`**。`policy_node` 只認一個固定介面，中間怎麼算由每個 policy 自己的「轉接程式」決定：

```
策略／網頁／搖桿
   ↓ 走或停、速度
指令層（共用）      速度範圍、速度變化限制
   ↓
轉接程式（每個 policy 自己的）   組觀測、推論、A1～A5 這類補償
   ↓ 目標角度 ＋「站穩／踏步中」狀態
安全與硬體層（共用） 角度限制、傾角、資料檢查、寫馬達。任何 policy 都不能關
```

轉接程式的介面：

| 函式 | 內容 |
|---|---|
| `reset()` | 進場時清掉歷史和補償的累積值 |
| `step(感測資料, 指令)` | 回傳它控制的關節目標 |
| `is_stable()` | 是否站穩、可以退場 |

- 現在的 `DeployV3` 幾乎就是這個形狀，拿來當第一個轉接程式，A1～A5 留在裡面不用拆。要補 `is_stable()` 和包一層統一的 `step`；A1 的修正做成選項，關掉時跟驗證過的行為一樣。
- 別人的 policy 有三種選擇：用 `DeployV3` 只改設定檔；自己寫轉接程式、什麼補償都不加；自己寫並加自己的補償。
- 補償預設都關，寫在該模型的設定檔裡打開，不再用檔名判斷。`DeployV3` 的 A2 目前預設是開的，要改成照設定檔。
- 載入時檢查：開了 A2 或 A3 但模型沒有原地踏步模式、開了 A1 但沒有旋轉指令，就拒絕載入。
- 轉接程式出錯或輸出異常 → 自動停掉 policy。算太久 → 算迴圈超時。

| 項目 | 放哪 | 備註 |
|---|---|---|
| 速度變化限制 | 指令層，共用 | 上限可由模型設定。現在只有搖桿有，策略用 API 送速度時沒有 |
| A1 保持航向 | 轉接程式，做成可重用的工具 | 走路 policy 建議開；投籃這種沒有旋轉指令的用不到 |
| A2 停步、A3／A4 被推、A5 安靜站立 | 轉接程式 | 只有需要的模型開 |
| B 訓練約定 | 模型設定檔 | 一定要跟訓練一致 |
| C 硬體、D 安全 | 共用層 | 不能關 |

跟 `DEPLOY_PATCHES.md` 不同的地方：它建議 A1 放共用指令層，這裡改放轉接程式。原因是 A1 要在模式切換之後才算，並依模式夾範圍，而且不是每個 policy 都有旋轉指令。

**A1 接上策略前要先修**（12-25 已在 `rl_control` 的複本修好，模擬證實有效；`kid_rl_ws` 原版沒動）：參考航向只在 `reset()`（進場）時歸零。
- 站著時航向仍在積分、參考不動。站著被轉動或陀螺漂移，下次開始走會自己轉回舊方向。建議每次從站立開始走時，把參考設成目前航向。
- 誤差沒有上限。實際轉得比指令慢時會一直累積，策略已經送 θ=0 還會繼續轉。建議限制累積量。
- 策略裡用來抵銷走歪的固定 θ（`CORRECT_theta`）會被當成真的要轉，用 A1 時要從 0 重調。

對流程的影響：
- `sendbodyAuto(0)` 後不等於不動，被推時還會踏步。API 加 `isPolicyStable()`，策略做手部動作前可以先看。
- `policyOff()` 要等 `is_stable()` 才退場，不能固定等時間；要有逾時，逾時怎麼處理見第 10 節。
- 手的動作可能被當成被推而觸發踏步，要先在 MuJoCo 測。
- policy 開著時不能做硬體歸零，會改到傾斜基準，讓 A3、A4 誤判。每次開 policy，策略看到的 yaw 也會跟著歸零。

## 6. 安全防護【定：一定要做；細節為建議】

| 狀況 | 動作 |
|---|---|
| 進場前 | 檢查腿扭力全開、讀值正常、IMU 正常、站正、腿在 stand 附近；不過就不進場 |
| 策略結束或當掉 | 停下，腿回 stand（`kill -9` 這種要約 20 秒才偵測到） |
| 緊急停止【定】 | 用機器人旁邊的馬達電源開關。背部的小開關（`is_start`）維持只管策略，`policy_node` 不接 |
| 傾角過大【定】 | 停 policy，腿慢慢回 stand |
| IMU 沒資料、模型輸出異常 | 同上，腿慢慢回 stand |
| 馬達沒資料 | 停 policy，不送移動指令。之後讀回來時：扭力還開著（只是 USB 斷線）→ **從當時的實際角度**慢慢回 stand；扭力是關的（斷過電）→ 不動、不上扭力，等人處理 |
| 網頁關扭力 | 全關或關到腿：立刻執行並直接結束 policy。只開關手的某一顆：分散到多圈寫，不卡迴圈 |
| policy 載入失敗 | 不進場並回報，不自動換成別的 policy |
| 迴圈超時 | 記錄並警告；連續超時的處理方式待定 |

重開 `policy_node`【定】：跟現在的 `driver_node` 一樣，只讀回扭力狀態和原本的目標，**不洩力、不動馬達、不自動走**。不做自動重啟。
注意：現在的 `policy_node_v3` 結束時會關扭力，不能沿用。

已知限制：
- 沒有腳底感測，無法可靠判斷機器人被抱起來。要規定先停 policy 再抱。
- 走到一半程式當掉，馬達會停在當下姿勢，可能是單腳站，要有人扶。

### policy 自動停掉【定：不鎖定】

不做另外的鎖定狀態，也不用網頁解除按鈕。發生下面的情形時，policy 自動停、腿慢慢回 stand、腿還給 motion，`/policy/state` 寫原因：

| 情形 | 門檻（`rl_deploy` 現有的值） |
|---|---|
| 快跌倒 | 傾角 > 30° |
| IMU 或馬達沒資料 | 超過 200 ms，例如線鬆掉、斷電 |
| 馬達讀值卡住 | 目標有在動（超過 1.3°），讀值卻連續 10 圈完全沒變。只看讀值不變會在安靜站立時誤判 |
| 轉接程式出錯、輸出不是正常數字 | 立刻 |

要再走就再呼叫一次 `policyOn()`，進場檢查（站正、扭力開、讀值正常）本來就會擋掉不該開的情況。比賽跌倒後，策略可以自己做起身動作，再 `policyOn()`。

## 7. 現有程式要處理的地方

| 項目 | 現況 | 要做的事 |
|---|---|---|
| 手的目標 | `policy_node_v3` 每圈把手、腰寫回站姿 | 改成保持 motion 最後的目標 |
| 頭部 | `policy_node_v3` 沒有掃描 ID 22、23 | 加入，並維持 `/joint_states` 有頭部角度 |
| stand | 存 stand 時會同時寫 `29.ini`，兩份一致 | RL 讀 `stand.ini`，每次退場都重讀 |
| motion 記錄的腿目標 | 只在 motion 自己送指令時更新 | 腿還給 motion 時要同步，否則下一個相對動作會讓腿突然跳 |
| IMU 頻率 | 小人型 launch 是 20 Hz | RL 要 50 Hz |
| IMU 歸零【定：開 policy 前站穩時歸零】 | 小人型是硬體歸零，會一起改掉 policy 的傾斜基準。`policy_node_v3` 自己進場時也會送硬體歸零，反過來把策略的 yaw 洗掉 | 進場時站穩後由 `policy_node` 自動硬體歸零（現在就是這樣）。policy 開著時收到 `/sensorset` 只把 yaw 用軟體歸零，因為 `mar2` 會在踏步中歸零、`sp` 會在開始走之後歸零 |
| 策略停下後的等待 | 多半固定等 0.5～2 秒 | 動腿前改用 `policyOff()` ＋ `waitStand()` |
| `us.py` 的 `walk_change()` | 用 `sendBodyAutoCmd(0,0,0)` 當停止，其實是原地踏步 | 改用 `sendbodyAuto(0)` 或 `policyOff()` |

### 實作細節【建議，標【定】的除外】

**狀態同步**

1. 【定】`policy_node` 發布一個狀態 topic `/policy/state`，內容：目前狀態、哪個 policy、走或停、站穩沒、現在控制哪些馬達、最近一次失敗的原因。有變化就發，另外固定每秒 10 次。策略 API、網頁、`motionpackage`、`walking_node` 都看這一個。
2. 【定】不區分網頁和策略：誰都能下指令，**最後一個指令有效**，兩邊靠狀態 topic 同步顯示。測試時網頁和策略不要同時控制走路。
3. 【定】`motionpackage` 訂閱狀態 topic，policy 開著時自己擋掉腿、不更新腿的 `last_goals`。
   - 有一個漏洞：它播動作清單時卡在 `sleep`，收不到狀態。所以 `policy_node` 收到 `/joint_commands` 時也檢查一次，腿不歸 motion 就丟掉。
   - 動作清單還在播時呼叫 `policyOn()`：拒絕。`motionpackage` 要發布「忙碌中」。
4. Undo／Redo 也走同一套過濾。policy 開過之後清掉 history，否則 Undo 會用舊的腿目標。
5. 還腿時，`motionpackage` 把腿的 stand 目標送一次（腿已經在那裡，不會動），並更新 `last_goals`。這樣 `walking_node` 記的站姿錨點也會是對的，它是從 motion 送出的目標抓的。

**API（不加執行緒）**

6. `waitPolicyReady()`、`waitStand()` 在函式裡建一個暫時的小 node 收狀態，等到就刪掉，不依賴策略自己的 spin。12-24 在桌機測過：單執行緒 `rclpy.spin` 的 timer 裡面呼叫，等得到，結束後 timer 照常跑。
7. 等待時要避免把上一次的狀態當成這次的：`policyOn()` 帶一個編號，狀態 topic 回報處理到第幾號。這只在 API 內部，寫策略的人看不到。
8. 策略結束的偵測：`policy_node` 看策略的發布者還在不在，不用策略送存活訊號。12-24 在桌機測：Ctrl+C 和程式出錯結束約 0.02 秒就知道；`kill -9` 或整個當掉要約 20 秒（ROS 2 預設）。
9. 等待逾時預設：`waitPolicyReady()` 10 秒、`waitStand()` 20 秒（12-27 從 15 改）。
10. API 加 `self.policy_state`。走到一半 policy 自動停掉時，策略不會收到例外，要看這個才知道已經停了。

**`policy_node` 的介面（12-25 寫好）**

- 收 `/policy/cmd`（String，JSON）。開、關、走、速度都走同一個 topic，先後順序才不會亂：`{"op":"on","name":"base","seq":1,"src":"node 名稱"}`、`{"op":"off","seq":2}`、`{"op":"walk","on":1}`、`{"op":"vel","v":[vx,vy,wz]}`。`src` 那個 node 不見了就自動停下、腿回 stand。
- 發 `/policy/state`（String，JSON）：state、policy、next、ids（policy 現在控制的馬達 ID，空的 = 沒開）、ready、walk、stopping、stable、vel、tilt、seq、fail。
- 階段 3 的程式 12-25 寫好（API、`motionpackage`、`walking_node`、`switch.py`、網頁、測試策略），改了什麼和跟規劃不同的地方在 `SIM_PHASE3.md`。
- 狀態另外有 `returned`（還過幾次）、`goal`（還回來的每顆停在哪，`null` = 扭力關掉過；之後有人動了就拿掉）；`{"op":"list"}` 會在 `/policy/list` 回全部 policy 名稱；`/package/MotionBusy` 是動作清單播放中。

**馬達【定：driver_node 的功能都不能少】**

11. 每圈照常讀**全部**馬達，跟 `driver_node` 一樣，不再只讀腿。之前量過讀全部約 6.5 ms、只讀腿 4.3 ms，所以每圈大約多 2 ms，階段 0 要確認。這個 6.5 ms 是 21 顆，**沒有算頭 22、23**（`rl_deploy` 不掃頭；小黑的頭獨佔 P2 一條），寫 `policy_node` 後要重量。
12. 每圈固定讀位置＋速度＋電流（腿的速度是 policy 必要的）。`/set_motor_read` 只決定要不要發布，不改讀取設定。
13. 【定】加讀電壓，照 `kid_rl/throw/real/DRIVER_VOLTAGE.md`：每秒輪流讀一顆（位址 144），發布 `/battery_voltage`（Float32，V），最近 10 秒的中位數。該 patch 還沒上過實機。
14. 進場檢查「腿在 stand 附近」：先用每顆 5°，看實測再調。

**速度**

15. 模式判斷：vx、vy 都是 0 → 原地；其他 → 前進。用「變化限制之後」的值判斷，前進的速度降到 0 才切原地，否則旋轉上限會突然從 0.47 跳到 1.10 rad/s。
16. 超過模型速度範圍時夾住並警告。

**其他**

17. 保留 `rl_deploy` 的紀錄功能，但存檔放背景執行，不在迴圈裡存。
18. 【定】`walking_node` 也訂閱狀態 topic：policy 開著時不接受開始走。否則有人在舊的 Walking 頁按了走，`policyOff()` 後腿會突然跟著它動。
    `walking_node` 正在走或正在停時呼叫 `policyOn()`：拒絕（判斷方式：最近 0.3 秒還有腿的指令進來）。
19. 傳統走路經過 `policy_node` 時，寫入順序跟 `driver_node` 不同（改成先讀後寫），階段 2 要確認傳統步態走起來跟原本一樣。

已知但第一版不處理：策略的程式還活著、主迴圈卡死時，機器人會照最後的速度繼續走。現在的系統也是這樣。

### 測試用複本【定】

測試時不改 `ros2_kid`，複製一整包來改，實測成功後再決定怎麼合併。

複製後一定要處理的事：
- **路徑寫死**：至少 8 個程式檔寫死 `~/ros2_kid/...`（`camera.launch.py`、`camera_only.launch.py`、`settings_io.py`、`motionpackage.py`、`image.py`、`walking_web_bridge.py`、`yolo_detector_node.py`、`rc.py`，`mar`、`obs` 也有）。沒改的話，在複本按存 stand 或存動作，會寫進原本的 `ros2_kid`。
- 套件名稱相同，同一個終端機只能 source 其中一包；`build`、`install` 不要複製，重新編譯。
- 兩包不能同時開，會搶馬達序列埠。
- 複製之後，原本那包的動作和參數再有修改，不會自動同步過來。

**12-24 已在本機建立 `~/ros2_kid_rl`**（在本機試編譯過，7 個套件都過；還沒放到小白、還沒寫 `rl_control`）：
- 從 `ros2_kid` 的 `3917778`（12-24 17:13，小白推的）複製。
- 拿掉 `src/rl_driver`、`src/rl_deploy`、`hurocup_interface/RLControl.html`。
- 19 個檔案的 `ros2_kid` 路徑改成 `ros2_kid_rl`，除此之外內容不變。說明文件（`.md`、`.rst`）裡的指令沒改，照貼會動到原本那包。
- 拿掉 GitHub 遠端（`origin`），在複本執行 `git_sync.sh` 會停在連線檢查，不會推到正式 repo。`git diff` 可以看複本跟原版差在哪。

## 8. 可行性

結論：可行，主要未知數是全系統同時跑時的迴圈時間。

小人型 t20～t23 紀錄（約 26 分鐘，額度是每圈 20 ms）：

| 項目 | 中位 | 99% |
|---|---|---|
| 一整圈 | 5.7 ms | 10.9 ms |
| 讀腿那條匯流排 | 4.3 ms | 5.5 ms |
| 推論（CPU） | 0.38 ms | 1.45 ms |

- 這是用 RL 專用 launch 跑的，該 launch 不包含相機、影像和策略。全系統的 CPU、GPU 使用率還沒量。
- t11 曾因背景程式搶 CPU，迴圈卡到 37～95 ms 而跌倒，所以這項要最先測。
- 推論放 CPU 就好。時間主要花在 USB 讀馬達，GPU 幫不上，還會跟 YOLO 搶。

其他風險：
- 過渡時腿照固定軌跡移動，沒有平衡控制。目前 stand 和 policy 站姿最多差 24°。
- policy 站立不是推不倒。t23 在軟地面上站 1～2 秒就歪到 5°，反覆踏步後倒下，綠地毯上要另外測。
- 基礎 policy 訓練時手是固定的，揮手或拿東西會影響平衡，要實測。

大人型：
- 有利：driver 每圈已經是先讀後寫，推論可以插在中間；Xsens 歸零是軟體做的，並另外提供絕對角。
- 要確認：迴圈時間、driver 沒有小人型的 `clearPort` 修補、扭力指令在迴圈裡逐顆讀寫、IMU 多一層 50 Hz 轉發的延遲。
- 前提：要先有大人型的基礎走路 policy。

## 9. 實作順序

**12-24 REAL_TEST_01（小黑）結果**：複本可用、存檔沒有寫到原本那包。階段 0 沒過：RL 程式自己就吃約 6.9 顆 CPU，是 numpy（OpenBLAS）多執行緒空轉（REAL_TEST_02 證實）；相機＋影像＋網頁＋YOLO 只要約 1.3 顆。

**REAL_TEST_02（小黑）結果**：設 `OPENBLAS_NUM_THREADS=1` 後 RL 只要約 0.6 顆 CPU，全部一起開（含 YOLO、走路）沒有任何一圈超過 20 ms。C 輪加讀手臂後 99% = 15.3 ms，差 0.3 ms，因為 CPU 自動降到 729 MHz，加上每秒印一次觀測。`policy_node` 必須做到：
1. 推論限制單執行緒（launch 設 `OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`）。
2. CPU 固定最高速（`sudo jetson_clocks`，開機自動執行；還沒測）。
3. 迴圈裡不印東西、不格式化字串，跟存檔一樣丟到背景。

**12-25 階段 1（模擬）結果**：進場、走、停、換 policy、隨機指令都 0 倒；移動時間縮到 0.4 秒也 0 倒。弱點：雙手前伸走路會倒（WB2 的限制）、走路中突然停掉 policy 約一半會倒。全文 `SIM_PHASE1.md`。

**12-25 階段 3 程式（模擬）結果**：整套真的程式接 MuJoCo，測試策略 4/4、隨機開關走 9/9、推倒 2/2 都正確。傳統步態用預設參數在模擬裡約 2.5 秒會倒，跟這次修改無關。全文 `SIM_PHASE3.md`。

**12-25 補測**：特化 policy 的範例兩個＋說明文件（`~/ros2_kid_rl/src/rl_control/POLICY_GUIDE.md`）；9 支舊策略改版前後送出的指令相同；整套連續跑 50 分鐘 172 輪 0 倒、記憶體 30 分鐘後不再增加；修了「啟動漏掉一顆馬達」和「API 讓 `sp` 變慢」。真機化模擬、走路中干擾、迴圈變慢這三項由走路訓練那邊先處理。

「準備」和「階段 0」的上機步驟和結果在 `REAL_TEST_01.md`、`REAL_TEST_02.md`（小黑，12-24 測完）；`REAL_TEST_01_WHITE.md` 是小白版，還沒測。兩台的核心程式只差 `switch.py` 的 pitch／roll 正負號（小黑 `[-y, -p, -r]`、小白 `[-y, p, r]`）和站姿動作，合併時要能每台各自設定。工具在 `test01/`。

【定】先用目前手上的小人型模型測試整個框架；特化 policy 的標準等測完再跟大家統一，之後才串入各項目。小人型短期內不會每個項目都有模型。

【建議】測試用的兩個模型：`base` 用哪顆模型【待定】，等使用者確認；T 當「假的特化 policy」。T 沒有開 A3，可以順便測「補償跟著模型走」。跟 WH／WB 相比，T 的週期（0.7 s 對 0.6 s）和站姿（膝差約 21°）都不同，正好能測切換。

| 階段 | 內容 | 通過條件（數字為暫定） |
|---|---|---|
| 準備 | 複製 `ros2_kid`、改掉寫死的路徑 | 用複本跑原本的系統正常，且原本那包的檔案沒被改到 |
| 0 | 小人型用現在的 `rl_deploy` ＋ 相機、影像、rosbridge、網頁、YOLO 一起開（不開 driver、motion；`walking_node` 開著但不走），量迴圈時間和 CPU、GPU | 99% < 15 ms（現在的 `rl_deploy` 走路時不讀手臂，量到的值先加 3 ms 再比），不能連續 3 圈以上超過 20 ms |
| 1 | 先寫不碰 ROS 的部分（狀態機、指令層、安全、轉接程式），在 MuJoCo 測進場、走、停、退場，找最短過渡時間；測速度突然大變、站著時動手會不會誤觸發踏步、修正後的 A1 | 每種情況多次不倒 |
| 2 | `policy_node` 先只當 driver 用 | motion、傳統走路、頭、扭力、網頁跟原本一樣 |
| 3 | 接基礎 policy、API、安全防護、網頁；重量一次迴圈時間 | 吊著 → 地面，反覆進出不倒，每項防護都觸發過 |
| 4 | 拿現有模型當假的特化 policy | 換項目、換 policy、載入失敗都處理正確 |
| 5 | 小人型用一支測試策略跑完整流程（走、停、動手、關 policy、全身動作、再走） | 連續多次完成 |
| 6 | 跟大家統一標準；規格、範例、檢查工具交給項目負責人 | 別人能照文件放進一個 policy |
| 7 | 大人型：量時間 → 馬達層 → 基礎 policy → 比賽項目 | 每步同小人型的標準 |
| 8 | 帶著修正回小人型比賽 | — |

## 10. 還要決定的事

### 12-25 模擬後要定

- 走路中 policy 自動停掉時，要不要先用 0.3 秒把腳放下再慢慢回 stand：**使用者 12-25 說先不處理**，等新模型再看（現在照「慢慢回」，`fault_plant_s: 0`）。
- `base` 會換成使用者的新模型，拿到後要重跑 `sim_suite`。
- 實機進退場的移動時間：先用 3 秒，正常後試 1.5 秒。

### 測試前要定

1. `base` 用哪顆模型：測試需求寫在 `MODEL_REQUIREMENTS.md`，由走路訓練那邊測完決定。
2. 以哪一份 `stand.ini` 為準。12-24 小白推上去後，小白、GitHub、本機已是同一份（WS 差 0.35°）；要確認比賽就用這份。

### 複本注意（12-24 從 GitHub 重抓後）

- `~/ros2_kid` = GitHub `3917778`（12-24 17:13）。舊的在 `~/ros2_kid_backup_20261224`，`obsmap_*` 已經上 GitHub。
- 複本已建立，內容見第 7 節「測試用複本」。

### 12-24 已定

- 策略結束或當掉（含 Ctrl+C）：自動停下、腿回 stand。
- 背部開關撥到 STOP：策略自己呼叫 `policyOff()`。
- ~~策略在跑時網頁不能走~~ → 改為不區分網頁和策略，兩邊同步狀態，最後一個指令有效。
- API 直接給速度（m/s、rad/s），不用步長。
- IMU 在開 policy 前站穩時歸零。
- `driver_node` 的功能都要保留，每圈讀全部馬達，並加讀電壓。
- 網頁選的項目跟實際執行的策略不同：以執行的策略為準並警告。只適用 policy；動作檔、HSV、相機仍照網頁選的項目載入，所以看到警告還是要去網頁改。
- ~~跌倒後要有人在網頁解除~~ → 改成自動停掉、不鎖定，見第 6 節。
- `policy_node` 和 `walking_node` 一起開，每個項目自己選 RL 或傳統走路。
- `walking_node` 跟 `motionpackage` 一樣訂閱 `/policy/state`，policy 開著時不動腿。
- `policyOff()` 12 秒內（12-27 從 5 改）等不到站穩：不退場、維持 policy 平衡，`waitStand()` 回 `False`。這次的要求就取消，要退場得再呼叫一次。
  - 例外【建議】：策略當掉引起的退場沒有人會再呼叫，所以一直等到站穩為止，然後退場。

### 測試後再定

5. 特化 policy 的規格和轉接程式介面（跟大家統一）。測試階段先用 `DeployV3`。
6. ~~非走路 policy（例如投籃）怎麼開始和結束~~ → 12-28 已定。
7. 大人型基礎 policy 的負責人與進度。
8. 複本測試成功後怎麼合併回 `ros2_kid`。
