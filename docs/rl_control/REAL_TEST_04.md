# 整合測試 04：同一套系統開 RL 走路（小黑 192.168.1.59，2026-12-26 寫，約 30 分鐘）

**為什麼：** 03 證明 `policy_node` 當 driver 沒問題。這次用同一個 launch **真的開 RL 走路**，用網頁和策略 API 控制，確認 RL、motion、傳統走路可以輪流用腿、不會搶。

**第一次上機的東西：** `policy_node` 的 RL 部分、API 新函式、`rl_test` 策略、RL 網頁、改過的 motion／傳統走路／IMU 程式。
**模型：** WB2，在小黑是第一次走。走得好不好這次不評，看的是流程。
**模擬過的：** 用小黑自己的 `stand.ini`，進退場、停下、隨機指令都是 0 倒。整套系統（用小白的站姿）也沒倒。

⚠️ **全程掛吊繩（放鬆），一個人在旁邊扶。** 腳要踩在地上，不要吊在空中開 policy。
⚠️ **停止：** 走路時按空白鍵（只停走路）。快倒了就扶住、關馬達電源。
⚠️ 網頁只能用文件裡的網址開。**網頁和策略不要同時控制走路。**

照順序貼，不用改內容。

---

## 0. 準備

**0-1** 03 的主程式和網頁都先關掉。

**0-2【實驗室電腦】看會更新哪些檔**（只看，不會傳）
```bash
{ cd ~/ros2_kid_rl && rsync -rcni -R --exclude __pycache__ src/rl_control src/motionpackage/motionpackage/motionpackage.py src/walking/walking/walking_node.py src/strategy/setup.py src/strategy/strategy/API.py src/strategy/strategy/rl_test hurocup_interface/RLWalking.html hurocup_interface/WalkingInterface.html hurocup_interface/index.html iclab@192.168.1.59:ros2_kid_rl/ && echo "=== 小黑的 switch.py 跟新的差在哪" && ssh iclab@192.168.1.59 cat ros2_kid_rl/src/motionpackage/motionpackage/switch.py | diff - ~/isaac_projects/rl_control/test04/switch.py; } 2>&1 | tee ~/kid_59_rl04_check.log
```
上半要剛好這 9 個檔（還有 1 行 `rl_test/` 資料夾）：`motionpackage.py`、`walking_node.py`、`setup.py`、`API.py`、`rl_test` 的 2 個、網頁 3 個。下半**以 `<` 開頭的只能有 2 行**（`if flag:` 和一行空白）。不一樣就停下來問 Claude。

**0-3【實驗室電腦】傳過去**
```bash
{ cd ~/ros2_kid_rl && rsync -a -R --info=stats1 --exclude __pycache__ src/rl_control src/motionpackage/motionpackage/motionpackage.py src/walking/walking/walking_node.py src/strategy/setup.py src/strategy/strategy/API.py src/strategy/strategy/rl_test hurocup_interface/RLWalking.html hurocup_interface/WalkingInterface.html hurocup_interface/index.html iclab@192.168.1.59:ros2_kid_rl/ && rsync -a ~/isaac_projects/rl_control/test04/switch.py iclab@192.168.1.59:ros2_kid_rl/src/motionpackage/motionpackage/switch.py && rsync -a ~/isaac_projects/rl_control/test04/ iclab@192.168.1.59:rl_test04/ && echo "傳好了"; } 2>&1 | tee ~/kid_59_rl04_push.log
```

**0-4【小黑 終端 1】編譯、檢查**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { colcon build --symlink-install --packages-select rl_control motionpackage walking strategy && source install/setup.bash && ros2 run rl_control check_policy base; ros2 pkg executables strategy | grep rl_test; grep -n "'yaw', 'pitch', 'roll'" src/motionpackage/motionpackage/switch.py; pgrep -af "driver_node|policy_node|walking_node|usb_cam_node|ros2 launch|http.server" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test04/build.log
```
要看到 `4 packages finished`、`✅ base`、`strategy rl_test`、`[-y, -p, -r]`、「沒有在跑」。
`stderr output` 的警告不用管。

**0-5【小黑 終端 1】CPU 固定最高速**（會問密碼；重開機就恢復）
```bash
sudo jetson_clocks && echo "好了"
```

---

## 1. 用網頁開 RL

**1-1【小黑 終端 1】開主程式**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test04/launch_1.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」。

**1-2【小黑 終端 2】提供網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test04/web.log
```

**1-3【實驗室電腦】開兩個網頁：動作頁、RL 頁**
```bash
xdg-open http://192.168.1.59:8000/hurocup_interface/MotionControlInterface.html; sleep 1; xdg-open http://192.168.1.59:8000/hurocup_interface/RLWalking.html
```
RL 頁要顯示「policy 沒開」，電壓有數字。

**1-4 站到地上：** 動作頁開全部扭力 → 按 stand → 放到地上，吊繩放鬆，手扶著。

**1-5 開關，還不走**

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | RL 頁：選 `base`，按「開 policy」 | 約 4 秒慢慢移到 policy 站姿，不跳。然後「policy 控制中」、「停，站穩」。**一直晃或往一邊倒就按「關 policy」** | |
| 2 | 站 10 秒 | 站得住，傾斜小於 4° | |
| 3 | 動作頁按 stand | **腿不動**，照樣站著；終端 1 印「腿被擋下」 | |
| 4 | RL 頁按「關 policy」 | 約 3 秒慢慢回 stand，不跳 | |
| 5 | 動作頁按 stand | 腿不跳 | |

**1-6 走路：** 再按「開 policy」，等站穩。每一項：先設速度 → 按「開始走」→ 走約 5 秒 → 按空白鍵 → 等「停，站穩」。

| # | 前後 | 左右 | 旋轉 | 走得如何 | 停下有站穩？ |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0（原地踏步） | | |
| 2 | 0.1 | 0 | 0 | | |
| 3 | 0.2 | 0 | 0 | | |
| 4 | −0.1 | 0 | 0 | | |
| 5 | 0 | 0.1（左） | 0 | | |
| 6 | 0 | −0.1（右） | 0 | | |
| 7 | 0 | 0 | 0.5（左轉） | | |
| 8 | 0 | 0 | −0.5（右轉） | | |

方向相反、很晃、一直踢腳 → 按空白鍵，不用做完，先記下來。

**1-7 切換**

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 前進 0.1 走路中，直接按「關 policy」 | 自己先停、站穩，再回 stand | |
| 2 | policy 關著，走路頁（上面選單的 Walking）原地踏步 5 秒，停 | 傳統走路跟平常一樣 | |
| 3 | 傳統走路停下後，RL 頁再「開 policy」，站穩後關掉 | 正常進場、退場。沒進場就把紅字記下來 | |

---

## 2. 用策略 API

RL 頁留著看狀態，**不要按**。機器人站在 stand、扭力開著、policy 是關的。

**2-1【小黑 終端 3】**（每一步按 Enter 才會做，做之前會先說要做什麼）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test04 && script -q -c "ros2 run strategy rl_test" ~/rl_test04/rl_test_1.txt
```
最後要看到「全部完成」。第 9 步（傳統走路）會自動跳過。

| 看哪一步 | 要看到 | 正常？ |
|---|---|---|
| 5 動手 | 兩手抬約 18° 再放下，身體站穩 | |
| 5 動手 | **兩手是往前還是往後？（左、右分開寫）** | |
| 6 執行 stand 動作 | 腿不動 | |
| 10 走路中直接關 | 自己停、回 stand | |

**2-2 走路中把策略關掉：** 再貼一次下面這個，按 Enter 到第 3 步開始前進，**走路中按 Ctrl-C**。
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test04 && script -q -c "ros2 run strategy rl_test" ~/rl_test04/rl_test_2.txt
```
要看到：機器人自己停下、站穩、回 stand，不會一直走。　正常？＿＿＿

---

## 3. 補 03：拔 USB
03 的紀錄裡沒有拔線，這次補。policy 關著、站在 stand：拔掉頭那條 USB（P2），等 3 秒插回去。
要看到：身體不受影響；終端 1 印「重連成功」；影像頁可以轉頭。　正常？＿＿＿

---

## 4. 收尾
**4-1** 扶住，動作頁關扭力，終端 1 按 Ctrl-C，等到印「迴圈時間紀錄」。終端 2 也按 Ctrl-C，關馬達電源。

**4-2【小黑 終端 3】看迴圈時間**
```bash
python3 ~/rl_test04/loop_summary.py 2>&1 | tee ~/rl_test04/loop.txt
```

**4-3【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t04_kuro/records && { rsync -av iclab@192.168.1.59:rl_test04/ ~/isaac_projects/rl_control/real_logs/t04_kuro/ && rsync -av iclab@192.168.1.59:rl_control_logs/ ~/isaac_projects/rl_control/real_logs/t04_kuro/records/; } 2>&1 | tee ~/kid_59_rl04_pull.log
```
然後跟 Claude 說「04 跑完了」，把上面幾張表的結果一起說。中間有問題停下來，也先做 4-1～4-3，紀錄才會存下來。

## 怎樣算過
- 1-5、1-7、第 2 節全部正常。
- 迴圈時間 POLICY 是 ✅：99% < 15 ms，而且沒有連續 3 圈以上超過 20 ms。

| | 03（policy 沒開） | 04 預期（policy 開著） |
|---|---|---|
| 一整圈 中位／99%，CPU 固定最高速 | 8.7／10.9 ms | 多推論和存紀錄，沒有預測值，要量 |

| 結果 | 下一步 |
|---|---|
| 全過 | 加 YOLO 再量一次時間；之後照 REAL_TEST_28 的結果換 `base` 模型 |
| 流程對、但走得差 | 先看 28 新模型的結果，不調 WB2 |
| policy 自己停掉 | RL 頁的紅字就是原因，跟紀錄一起給 Claude |

---

## 結果（12-26 小黑，21:11～21:21）

**RL 的流程和時間都過關。拔 USB 那項抓到兩個問題，已在本機複本修好，還沒上機。**

| 項目 | 紀錄顯示 |
|---|---|
| 進場、退場 | 8 次進、8 次退，全部正常，policy 沒有自己停掉過 |
| 走路 | 原地、前 0.1／0.2、後 0.1、左右 0.1、轉 ±0.5 都有走；最大傾斜 4.8°，停下都有站穩 |
| 旋轉 | 指令 ±0.5 → 實際約 +0.56／−0.57 rad/s；0.3 → 0.32 |
| 直走偏轉 | 每段 5° 以內 |
| policy 站著按 stand | 腿被擋下（網頁、策略各 1 次） |
| 走路中直接關 | 先停穩再回 stand |
| 傳統走路 ↔ RL | 傳統走路停下 1.6 秒後開 policy，正常進場 |
| `rl_test` | 全部完成 |
| 走路中 Ctrl-C 策略 | 1.4 秒後站穩、退場 |
| 迴圈時間（policy 開著，8529 圈，CPU 固定最高速） | 中位 10.2、99% 12.7 ms，只有 1 圈超過 20（32 ms）→ 過 |

- `loop.txt` **不能用**：主程式還沒關就跑，讀到的是 03 的舊檔。上面的時間取自每次 policy 的紀錄。
- 使用者：走得不錯；第 5 步兩手往前（跟程式的假設一致）。

**拔 USB（第 3 節）：** 三個馬達埠、IMU、相機、有線網路一起斷，使用者拔的是整個 hub（單獨拔 P2 要拆機器人）。

| 裝置 | 插回後 |
|---|---|
| 馬達 23 顆 | 都接回來，迴圈照常 50 Hz。但**沒有印「重連成功」** |
| IMU | **沒接回來，而且一直發同一筆舊資料** |
| 相機 | 沒接回來，系統認不到裝置（`device not accepting address`），要重插或重開機 |

**問題和修正（本機複本）：**
1. **IMU 卡住時 policy 不會停**：`switch.py` 斷線後照樣發舊資料，`policy_node` 只看有沒有訊息 → 改成數值超過 0.2 秒沒變就停掉。真機 8500 圈裡，整筆相同最多連續 1 圈，不會誤判。
2. **`switch.py` 斷線後不會重連**（原本就這樣）→ 改成關掉重開。
3. **好幾個埠同時重連，訊息會永久消失** → 修好。只影響訊息，馬達控制沒有受影響。

新測試在舊版會失敗、新版會過。其他自動測試和整套模擬（`rl_test`、`mix` 各 1 次）也過。小黑版的 `test04/switch.py` 已一起更新。

插回後扭力全關，是因為 21:22:41 馬達電源關過（05 的結果有說明），不是拔 hub 造成。下一步：`REAL_TEST_05.md`。
