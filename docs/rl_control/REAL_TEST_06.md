# 整合測試 06：新模型＋搖桿，整包測一次（小黑 192.168.1.59，2026-12-27 寫，約 40 分鐘）

**為什麼：** 共用走路模型換成 s2WSF_11500，搖桿也包進 `camera.launch.py` 了。這次把搖桿、網頁、策略 API、YOLO 全部用新模型走一遍，也測換 policy 和控制全身的 policy。
**第一次上機的東西：** `joy_node`、新模型放進這套系統（模型本身 12-26 在小黑走過，REAL_TEST_30）、鎖照 policy 的 `joints` 決定（以前固定鎖腿，所以 motion、walking 也改了）、換 policy。
**這顆模型本來就會的事，不算問題：** 左右移很慢（約 0.055 m/s），還會慢慢往後退。小黑的 stand 跟它差約 22°，所以開 policy 時腿會用 3 秒明顯移過去。
**關 policy 時它可能先多踏幾步才回 stand，最多等 12 秒：** 模擬裡 128 次有 4 次。如果紅字寫「12 秒內等不到站穩」，它還站著，再按一次關就好。有發生就記下來。
**不要做：** 雙手伸直往前走路、軟地或地毯、上板。

**按鍵**（括號是 Xbox）

| 按鍵 | 做什麼 |
|---|---|
| △（Y） | 開 policy，拿到控制權。**沒按 △ 之前，推搖桿不會動** |
| 左搖桿／右搖桿左右 | 前後、左右移／旋轉。放開就停 |
| 十字 上／下 | 速度檔 25／50／75／100%，一開始是 50% |
| ×（A） | 停。網頁或策略在走也停得下來 |
| ○（B） | 用 0.2 m/s 前進 8 秒自己停 |
| □（X） | 關 policy，回 stand |
| Options（☰）按住 1 秒 | 扭力沒開 → 全開；已經開著 → 回 stand |
| L1＋R1＋Create（LB＋RB＋⧉）按住 1 秒 | 扭力全關，**會軟倒，先扶住** |

⚠️ **全程掛吊繩（放鬆），一個人在旁邊扶。** 快倒了就扶住、關馬達電源。
⚠️ **不要同時開舊的 `joy_teleop`。** 網頁只能用文件裡的網址開。

---

## 0. 準備

**0-1【實驗室電腦】檢查會更新哪些檔**（只看，不會傳）
```bash
mkdir -p ~/rl_control_logs/robot; python3 ~/isaac_projects/rl_control/test06/push.py 192.168.1.59 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl06_check.log
```
要看到 `✅ 檢查過了`。有 `❌` 就停下來，把畫面給 Claude。

**0-2【實驗室電腦】傳過去**
```bash
python3 ~/isaac_projects/rl_control/test06/push.py 192.168.1.59 --go 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl06_push.log
```
要看到 `✅ 傳好了，兩邊一樣`。

**0-3【小黑 終端 1】編譯、檢查**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { colcon build --symlink-install --packages-select rl_control motionpackage walking strategy && source install/setup.bash && ros2 run rl_control check_policy base t_test t_full; md5sum src/strategy/strategy/Parameter/policy/base/*.npz; ros2 pkg executables rl_control; ros2 launch usb_cam camera.launch.py --show-args | grep -A2 "'joy'"; ls /dev/video0 /dev/ttyACM* /dev/U2D2_*; pgrep -af "driver_node|policy_node|joy_teleop|walking_node|usb_cam_node|ros2 launch|http.server" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test06/build.log
```
要看到 `4 packages finished`、`✅ base`（控制 腿，最多差約 22°）、`✅ t_test`（控制 腿）、`✅ t_full`（控制 手、腰、腿）、`831e6fb9…  model.npz`、`7980d959…  ref_gait.npz`、`rl_control joy_node`、`'joy'` 那段說明、`/dev/video0`、`/dev/ttyACM0`、三個 `U2D2`、「沒有在跑」。

**0-4【小黑 終端 1】搖桿每顆按一次**（不會動機器人。先按 PS 鍵，等燈恆亮）
```bash
source ~/ros2_kid_rl/install/setup.bash && ros2 run rl_control joy_node --test 2>&1 | tee ~/rl_test06/pad.log
```
要看到「✅ 搖桿…」。左搖桿往前是「前 +」、往左是「左 +」、右搖桿往左是「左轉 +」。每顆按鍵名稱都對（`create`、`options` 也要按）。Ctrl-C 離開。
**名稱或方向不對就停，不要往下做。**

**0-5【小黑 終端 1】CPU 固定最高速**
```bash
sudo jetson_clocks && echo "好了"
```

---

## 1. 開起來

**1-1【小黑 終端 1】主程式**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test06/launch.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」、「✅ 搖桿…」。

**1-2【小黑 終端 2】網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test06/web.log
```

**1-3【實驗室電腦】開動作頁、RL 頁、影像頁**
```bash
for p in MotionControlInterface RLWalking ImageProcessInterface; do xdg-open http://192.168.1.59:8000/hurocup_interface/$p.html; sleep 1; done
```

---

## 2. 只用搖桿

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 還掛著，Options 按住 1 秒 | 扭力全開 | |
| 2 | 放開，再按住 1 秒 | 回 stand。然後放到地上，吊繩放鬆，手扶著 | |
| 3 | **沒按 △**，推左搖桿 | 不動 | |
| 4 | 放開搖桿，按 △ | 約 4 秒後站好，沒有自己走 | |
| 5 | 慢慢推：前、後、左、右、左轉、右轉，每個約 5 秒，放開 | 方向都對，放開就停 | |
| 6 | 十字下按一次（25%），前進 5 秒；再按上回 50% | 變慢 | |
| 7 | 前進中按 ×，左搖桿**繼續推著** | 停下，而且沒有再走 | |
| 8 | 放開搖桿，按 ○ | 前進 8 秒自己停 | |
| 9 | 按 □ | 站穩後回 stand | |

## 3. 跟網頁一起用

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | RL 頁「開 policy」，站好後推搖桿 | 不動（搖桿沒有控制權） | |
| 2 | RL 頁原地踏步，按搖桿 × | 停下 | |
| 3 | 按 △，推前進 3 秒 | 不用重新進場，直接能走 | |
| 4 | **站著時**關掉搖桿（PS 鍵按住約 10 秒） | 照樣站著；終端 1 印「搖桿斷線」 | |
| 5 | 重新連上搖桿，推前進 | 能走 | |
| 6 | 放開，等站穩，RL 頁「關 policy」 | 回 stand | |

## 4. 換 policy、控制全身的 policy

`t_test` 是地形用的模型，站得比較低。`t_full` 的腿跟 `base` 一樣，但手也歸它，兩手會一直慢慢前後擺 ±10°，**這是正常的**。
換的時候會先停、回 stand、再換，要 8～14 秒，這段手扶著。全部用 RL 頁和動作頁，不用搖桿。

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | RL 頁開 `base` | 「policy 控制的馬達」是**腿** | |
| 2 | 前進 0.10 走著，直接選 `t_test`、按「開 policy」 | 停下 → 回 stand → 站低一點，沒有自己走 | |
| 3 | 前進 0.10 走 5 秒，停止 | 能走，停得住 | |
| 4 | 選 `t_full`、按「開 policy」 | 變成**手、腰、腿**，兩手慢慢擺 | |
| 5 | 動作頁對 ID 1 送一個小動作（+100），再按 stand | **手和腿都不照做**，機器人照樣站著 | |
| 6 | 原地踏步 5 秒、前進 0.10 走 5 秒，停止 | 能走，手照樣擺 | |
| 7 | 選 `base`、按「開 policy」 | 手回 stand 停住，變回**腿** | |
| 8 | 動作頁對 ID 1 送 +100，再送 −100 | 手會動，而且**沒有突然跳** | |
| 9 | 「關 policy」，再按動作頁 stand | 回 stand，沒有突然跳 | |

## 5. 策略 API（加開 YOLO）

**5-1【小黑 終端 3】YOLO**，等影像頁有畫面
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~ && PYTHONUNBUFFERED=1 ~/yolo_env/bin/python3 -m strategy.sp.sp_yolo_node --ros-args -p model_path:=$HOME/ros2_kid/src/strategy/strategy/sp/best11.engine 2>&1 | tee ~/rl_test06/yolo.log
```

**5-2【小黑 終端 4】測試策略**（站在 stand、扭力開著、policy 關著。每一步按 Enter 才做）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test06 && script -q -c "ros2 run strategy rl_test" ~/rl_test06/rl_test.txt
```

| 看什麼 | 要看到 | 正常？ |
|---|---|---|
| 前進那一步，**推一下搖桿** | 沒影響，策略繼續走 | |
| 動手那一步 | 身體站穩 | |
| 最後 | 印「全部完成」（傳統走路那步會自動跳過） | |

**5-3** 終端 3 按 Ctrl-C 關 YOLO。

**整體看起來：** 比 WB2 好還是差？哪個方向怪？＿＿＿

---

## 6. 收尾
**6-1** 扶住，L1＋R1＋Create 按住 1 秒關扭力。終端 1 按 Ctrl-C，等到印「迴圈時間紀錄」；終端 2 按 Ctrl-C；最後關馬達電源。

**6-2【小黑 終端 1】看迴圈時間**
```bash
python3 ~/rl_test06/loop_summary.py $(find ~/rl_control_logs -name 'loop_*.npz' -newer ~/rl_test06/build.log) 2>&1 | tee ~/rl_test06/loop.txt
```

**6-3【實驗室電腦】拉回來**（會對 md5，最後列出可以刪的，還不會刪）
```bash
mkdir -p ~/rl_control_logs/robot; python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t06_kuro 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl06_pull.log
```

**6-4【實驗室電腦】刪掉小黑上已經拉回來的**（看過上面的清單再貼。只刪 `rl_test01`～`06` 和 `rl_control_logs` 裡，這台已經有一樣的檔）
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t06_kuro --delete 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl06_delete.log
```
然後跟 Claude 說「06 跑完了」，不正常的那幾格一起說。

## 怎樣算過
- 第 2、3、4、5 節全部正常，policy 沒有自己停掉。
- 迴圈時間 POLICY：99% < 15 ms，跟 05 差不多（搖桿程式每秒只看 20 次，預期幾乎不影響）。

| 結果 | 下一步 |
|---|---|
| 全過 | 小黑完成。同一份文件改成小白版再測一次；WSF2 練好只換模型檔 |
| 搖桿連不上、按鍵不對 | 把 `pad.log` 給 Claude；其他功能不受影響，可以先用 `joy:=false` 開 |
| 第 4 節手突然跳、或擋不住 | 馬上關 policy，記下是哪一格。`base` 不受影響，其他照測 |
| 搖桿跟網頁搶 | 記下是哪一格，給 Claude |
| 走得比 REAL_TEST_30 差 | 記下方向和情況。WB2 備份在 `rl_control/policy_backup/WB2/`，可以換回去比 |

---

## 結果（12-28 小黑，10:34～10:42）→ 過

使用者：全部都正常。log 在 `real_logs/t06_kuro/`，小黑上的已刪。

| 項目 | log 看到的 |
|---|---|
| 只用搖桿 | 六個方向都走過，另外也推到 100%（前 0.40、後 0.30）；最大傾斜 5.0° |
| × 停 | 推著搖桿按 ×，停下後沒有再走；網頁踏步時也停得下來 |
| 搖桿關掉再連 | 站著斷線 12 秒，policy 沒受影響，連回來能走 |
| 走路中 `base` → `t_test` | 停下、回 stand、再站好，約 9 秒 |
| 站著 `t_test` → `t_full` → `base` | 各約 8 秒 |
| `t_full` 開著時動 ID 1、按 stand | 都被擋下；踏步 7 秒、前進 5 秒正常，最大傾斜 3.6° |
| 換回 `base` 後動 ID 1 | 會動，每圈最多 1.6°，沒有突然跳 |
| 策略 API | `rl_test` 全部完成，最大傾斜 4.5° |
| 進退場 | 開 8 次、關或換 8 次都正常，每次都站穩才退場，沒有碰到 12 秒上限 |

**迴圈時間（CPU 固定最高速）：** policy 開著 273 秒，中位 10.1、99% 12.6 ms（門檻 15），超過 20 ms 只有 1 圈（33.8 ms，單獨一圈，04、05 也各有一次）。

**log 確認不到、或沒照文件做滿的：**
- 0-4 按鍵檢查沒跑起來（`Package 'rl_control' not found`）：文件少了 `source`（0-3 的 source 在 `| tee` 前面的子 shell 裡，不會留下來）。已補上。實際操作時按鍵和方向都對。
- ○ 只走 2 秒就按 × 停了，「8 秒自己停」沒有在真機看到（自動測試有過）。
- 各方向多半走 1～3 秒，不是 5 秒；長時間走路看走路訓練那邊的測試。
- 「沒按 △ 推搖桿不動」「策略在走時推搖桿沒影響」本來就不會寫進 log，以使用者看到的為準。
