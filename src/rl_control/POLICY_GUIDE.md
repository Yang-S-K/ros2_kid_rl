# 做一個自己項目的 policy

給各項目負責人：你訓練好一個模型（例如上樓梯、推重物走路，或連手一起控制的），想在策略裡用 `policyOn("項目/名稱")` 開它。

一般走路不用自己做，直接用共用的 `policyOn("base")`。大家都要遵守的事在 [RULES.md](RULES.md)。

## 1. 流程

1. 照第 3 節把模型和設定放進項目資料夾
2. `check_policy`：確認載得進去（任何電腦都可以）
3. `sim_run`：在模擬裡走一遍（只能在實驗室那台有 `kid_v2` 的電腦）
4. 上機：扶著，從慢速開始

## 2. 模型要符合的條件

- 50 Hz，至少控制**全部 12 顆腿馬達**（ID 10～21）。要連手、腰、頭一起控制，在 `joints` 宣告；沒宣告的由策略和 motion 控制，隨時會動。
- **一定要會站**：速度給 0 時能自己站穩，手在動也要站得住。開和關都要靠它站著。
- 站姿可以跟別的 policy 不同。開的時候腿會花 3 秒從 stand 移到你的站姿，這段沒有平衡控制，所以**站姿離 stand 越近越好**，移動途中也不能倒。
- 開的時候，機器人站直的角度跟你設定的不能差超過 8°，不然會被擋下。

## 3. 放哪裡

```
~/ros2_kid_rl/src/strategy/strategy/<項目>/Parameter/policy/<名稱>/
    policy.yaml        設定（一定要有）
    adapter.py         轉接程式：感測資料 → 你的模型 → 馬達目標
    model.npz          模型，檔名和格式自己決定
```

放好就能用，不用改 `setup.py`，也不用編譯。例：`sr/Parameter/policy/up_stair/` → `policyOn("sr/up_stair")`。

**改了檔案要重開 `camera.launch.py`**：policy 載入後會一直留著，不會重讀。

### policy.yaml

```yaml
robot: kid
adapter: ./adapter.py             # 或 deploy_v3（內建）
model: model.npz
joints: legs                      # 控制哪些馬達，見下表。不寫就是 legs
command_slew: [0.4, 0.2, 1.2]     # vx, vy, wz 每秒最多變多少，照訓練時的設定
params:                           # 自己要用的設定，adapter.py 會收到
  stance_file: ref_gait.npz
```

欄位名稱打錯會載入失敗，並告訴你是哪一個。

### 連手一起控制

| `joints` | 馬達 ID |
|---|---|
| `legs` | 10～21 |
| `arms`、`waist`、`head` | 1～8、9、22～23 |
| `body`、`all` | 1～21、1～23（含頭） |
| 組合 | `legs+arms`，或 `[legs, 1, 5]` |

- 宣告的馬達在 policy 開著時，策略和動作檔都動不了，關掉後才還回去。
- 腰（9 號）的增益固定是 P 380、D 500（止住站著時的左右晃），其他馬達是出廠的 P 800、D 0。要讓 policy 控制腰，訓練時腰要照 380／500 設。
- `adapter.py` 的 `ids`、`stance`、`step()` 回傳都要剛好是這些馬達。範例：`Parameter/policy/t_full/`（腿用 `base`，手自己擺）。
- 開的時候手從哪裡開始都可以，會直線移到你的站姿，每秒最多 30°。**不會避開身體**，先用動作檔把手放到安全的位置再開。
- 手離站姿最多約 53°，要更大加一行 `range_deg: {arms: 120}`。
- 關的時候手會回 stand。手上拿著東西就加一行 `exit_hold: arms`：手停在最後的位置，只有其他的回 stand，換成別的 policy 也不會鬆開。之後手歸策略，要放下東西由策略做動作。
- `jm.tick_to_q()`、`jm.q_to_tick()` 只有腿。手、腰、頭的方向和零點參考 `rl_control/tools/sim_run.py` 的 `UPPER`，ID 3、7 沒有，要自己量。

### 不走路的動作（投籃、抓東西）

開和關跟走路一樣，差別是有「做完」這件事：

```python
self.policyOn("bb/pick")                # 站好，還不會動
if not self.waitPolicyReady(): return
self.sendbodyAuto(1)                    # 開始做
if self.waitPolicyDone(10): ...         # 做完而且站穩了
self.policyOn("base")                   # 換成走路，手停在原地（exit_hold）
```

- 範例是 `Parameter/policy/t_hold/`：腿用 `base` 站著，手往前抬，抬完停住。
- 用 `cmd.mode` 判斷開始了沒，`limits` 全部填 0。
- 做到一半 `is_stable()` 要回 `False`，做完站穩才回 `True`。
- 開始和做完時，都要能用自己的站姿站穩；`sendbodyAuto(0)` 時要能停下來。
- 做完不代表成功，有沒有抓到、有沒有投進要用影像看。
- 拿著東西的 policy 接下一個會控制手的 policy 時，手會直線移到新的站姿，所以新的站姿要設成拿著東西的樣子。

## 4. 轉接程式怎麼寫

先看你是哪一種，從範例複製一份來改。範例在 `strategy_example/Parameter/policy/`，兩個都在整套模擬裡跑過。

| 你的模型 | 用哪個 |
|---|---|
| 跟共用走路同一套訓練（KID-V3），觀測一樣 | 不用寫程式，`adapter: deploy_v3`，照抄 `Parameter/policy/base/policy.yaml` |
| 同上，但想加一點自己的東西 | `patched_walk`：繼承內建的，只改 `step()` |
| 觀測、關節順序或週期不一樣 | `own_walk`：從頭寫，標 ★ 的地方要跟你的訓練一致 |

要寫的就是一個 `class Adapter(BaseAdapter)`：

| | 做什麼 |
|---|---|
| `__init__(folder, model, params)` | 讀模型，設定 `ids`、`stance`（站姿，刻度）、`limits`（速度範圍）。可以慢 |
| `reset()` | 每次開的時候呼叫，把上一次留下的歷史、相位全部清掉 |
| `step(s, cmd)` | 每 20 ms 一次，回傳 `joints` 全部馬達的 `{馬達 ID: 目標刻度}` |
| `is_stable()` | 現在站穩了嗎。**關 policy 要等它回 `True`**，永遠不回 `True` 就關不掉 |

`s` 是感測資料：`pos`、`vel`（用馬達 ID 查）、`quat`、`gyr`、`acc`。`cmd` 是指令：`mode`（站立／原地／前進）和 `vx, vy, wz`，已經夾在你的 `limits` 裡。

最容易錯的地方：

- **IMU 是倒著裝的**，要先轉成身體座標，照抄 `own_walk` 第 1 步。
- **角度和刻度**：一律用 `jm.tick_to_q()`、`jm.q_to_tick()`，不要自己乘。方向和零點每顆不同。
- **關節順序**：用訓練的順序，不是馬達 ID 的順序。
- `step()` 要在幾 ms 內算完，裡面不要 `print`、存檔、`sleep`。
- `adapter.py` 不能 `import` 同資料夾的其他 `.py`，全部寫在同一支。
- 模型建議轉成 `.npz` 用 numpy 算（範例就是）。要用 onnxruntime 或 torch 的話，先確認機器人上有裝。

不用自己做：角度上限、快跌倒、IMU 或馬達沒資料，共用的程式都會處理。發生時 policy 會停掉，慢慢回到 stand。

## 5. 檢查

機器人或自己的電腦（先 `source` 工作區）：

```bash
python3 -m rl_control.tools.check_policy sr/up_stair
```

會印出速度範圍、站姿跟 stand 差幾度；失敗會寫原因。

實驗室那台，在模擬裡跑 4 次，每次開 → 各方向走 5 秒 → 停 → 關 → 再開：

```bash
cd ~/ros2_kid_rl/src/rl_control
~/microduck_rl/.venv/bin/python -m rl_control.tools.sim_run sr/up_stair 4 2>&1 | tee ~/sim_run_up_stair.log
```

模擬是平地，也沒有搬東西。樓梯、重物要在你自己的訓練環境測。

## 6. 策略裡怎麼用

```python
self.policyOn("sr/up_stair")            # 機器人要先站在 stand
if not self.waitPolicyReady():          # 約 4 秒。沒開成功會印原因，這時不能照常往下做
    return
self.sendVelocity(0.10, 0.0, 0.0)       # 前後、左右 m/s，旋轉 rad/s
self.sendbodyAuto(1)                    # 開始走
...
self.sendbodyAuto(0)                    # 停，policy 繼續平衡
self.policyOff()
if self.waitStand():                    # 腿回到 stand 之後，才能做全身動作或傳統步態
    self.sendBodySector(5)
```

- 直接 `policyOn()` 另一個就會切換，會先停下、回 stand、再換成新的。走路中換要 8～14 秒，等待要寫 `waitPolicyReady(25)`。
- policy 開著時，它控制的馬達不照動作檔做，其他照做。現在是哪些看 `self.policy_state["ids"]`。
- 會控制手的 policy，要等手的動作清單播完才能開。
- 手抬著或拿著東西走路，現在的 `base` 停下後偶爾會一直踏步，`waitStand()`、`waitPolicyReady()` 可能失敗，要再叫一次。
- 走到一半可能自己停掉（例如快跌倒）。看 `self.policy_state["ready"]` 和 `["fail"]`。

完整說明在 API 文件的 Walking 頁。

## 7. 第一次上機

- [ ] `check_policy` 過了，站姿跟 stand 差幾度心裡有數
- [ ] 模擬跑過
- [ ] 有人扶著，旁邊沒有東西
- [ ] 先只開不走，站 10 秒，推一下看會不會抖
- [ ] 從 0.05 m/s 開始，一次只試一個方向
