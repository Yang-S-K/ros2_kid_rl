# RL 走路使用規範（小人型）

給寫策略的人和做 policy 的人。`base` 和 `rl_control` 有問題、想改，先找維護人：楊舒凱

## 所有人

- 照平常開 `ros2 launch usb_cam camera.launch.py` 就好。**不要另外開** `driver_node`、舊的 RL 程式、`joy_teleop`，會搶馬達。
- 上機一定有人扶，旁邊一支搖桿。**按 ×（A）隨時停得下來**，網頁或策略在走也一樣。
- 每台機器人有自己的 `stand.ini`，不要複製到另一台。
- 要重存 `stand.ini` 先講。所有 policy 都從 stand 進場、回到 stand，改了就要重新測。
- `Parameter/policy/base/` 和 `rl_control` 不要自己改。

## 寫策略的人

範例：`strategy/rl_test/rl_test.py`。每個函式的說明在 API 文件的 Walking 頁。

| 要做什麼 | 怎麼寫 |
|---|---|
| 開 policy 前 | 站在 stand、扭力開著 |
| 開了之後 | `if not self.waitPolicyReady(): return`，沒開成就不能往下做 |
| 走路中換另一個 policy | 直接 `policyOn()`，等待寫 `waitPolicyReady(25)`，要 8～14 秒 |
| 走路中 | 每圈看 `self.policy_state["ready"]`。快跌倒、IMU 沒資料時 policy 會自己停 |
| 做全身動作、傳統走路前 | `policyOff()`，`waitStand()` 回 `True` 才做 |
| 策略要結束、開關撥到 STOP | 自己呼叫 `policyOff()` |

- 速度單位是 m/s 和 rad/s，舊的步長不能直接拿來用。
- **策略卡住時，機器人會照最後的速度一直走。** 迴圈裡不要有等不到就不往下的地方，等東西都要設時間上限。
- 用 `base` 走路時雙手不要往前伸直，模擬裡會倒。手抬著走，停下後偶爾會一直踏步。

## 做 policy 的人

做法和範例在 [POLICY_GUIDE.md](POLICY_GUIDE.md)。

- 50 Hz，一定要控制 12 顆腿，速度 0 時自己站得穩，站姿盡量接近 stand。
- 只放在自己項目的資料夾：`<項目>/Parameter/policy/<名稱>/`。
- 手上會拿東西的，加 `exit_hold: arms`。
- 上機前 `check_policy` 和 `sim_run` 都要過；第一次上機先只站不走，再從 0.05 m/s 開始。
- 資料夾裡放一個 `README.md`：模型從哪次訓練來、日期、測過什麼、什麼情況會倒。
