# 整合測試 07：小白第一次跑整包（小白 192.168.1.58，2026-12-28 寫，約 40 分鐘）

> ✅ 12-28 20:30 看過小白：沒有程式在跑、空間剩 33 GB、相機／IMU／三個 U2D2 都在、YOLO 環境和模型都對。可以開始測。

**為什麼：** 小黑 06 全過了，換小白測同一包。
**第一次上機的東西：**
- 小白第一次跑這包（複本 `~/ros2_kid_rl`，平常用的 `~/ros2_kid` 不會動到）
- 腰 9 號增益固定 P 380、D 500（policy 開或關都一樣），止住站著時的左右晃。**平常動作的腰也會變軟一點**，所以第 1 節要看
- 手停在原地（`exit_hold`）、`waitPolicyDone()`
- IMU 正負號改讀 `~/kid_robot.ini`
- 新的 RL 網頁（鍵盤 W A S D Q E、R 歸零、空白鍵停）

**模型：** `base` ＝ s2WSF_11500，跟小黑 06 一樣。小白的 stand 跟它只差約 0.4°，開 policy 時腿幾乎不動，**這是正常的**。
**關 policy 時可能先多踏幾步，最多等 12 秒。** 紅字寫「12 秒內等不到站穩」時它還站著，再按一次 OFF，記下來。
**不要做：** 手抬著走路、軟地或地毯、上板。

⚠️ **全程掛吊繩（放鬆），一個人在旁邊扶。** 快倒了就扶住、關馬達電源。
⚠️ **小白是 Xbox 搖桿：Y 開 policy、A 停、B 前進 8 秒、X 鍵關 policy。A 隨時停。** 不要同時開 `~/ros2_kid` 的主程式或 `joy_teleop`，會搶馬達。
⚠️ 網頁只能用文件裡的網址開，平常的書籤會開到原本那包。

---

## 0. 準備

**0-1【實驗室電腦】傳過去**（約 390 MB，第一次會久一點）
```bash
mkdir -p ~/rl_control_logs/robot; { rsync -a --info=stats1 --exclude .git --exclude __pycache__ --exclude /build --exclude /install --exclude /log --exclude /venv --exclude /snap --exclude '*.whl' ~/ros2_kid_rl/ iclab@192.168.1.58:ros2_kid_rl/ && rsync -a --exclude __pycache__ ~/isaac_projects/rl_control/test07/ iclab@192.168.1.58:rl_test07/ && echo "✅ 傳好了"; } 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl07_push.log
```

**0-2【小白 終端 1】換成小白自己的站姿、動作，再編譯、檢查**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { bash ~/rl_test07/own_params.sh && colcon build --symlink-install && source install/setup.bash && ros2 run rl_control check_policy base t_test t_full t_hold; md5sum src/strategy/strategy/Parameter/policy/base/*.npz; ls /dev/video0 /dev/ttyACM* /dev/U2D2_*; pgrep -af "driver_node|policy_node|joy_teleop|walking_node|usb_cam_node|ros2 launch|http.server" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test07/build.log
```
要看到「✅ 複本現在用這台自己的站姿和動作」、`packages finished` 而且沒有 `failed`、四個 `✅`（`base` 差很小）、`831e6fb9…  model.npz`、`7980d959…  ref_gait.npz`、`/dev/video0`、`/dev/ttyACM0`、三個 `U2D2`、「沒有在跑」。

**0-3【小白 終端 1】搖桿每顆按一次**（不會動機器人）
```bash
source ~/ros2_kid_rl/install/setup.bash && ros2 run rl_control joy_node --test 2>&1 | tee ~/rl_test07/pad.log
```
要看到「✅ 搖桿…」。左搖桿往前是「前 +」、往左是「左 +」、右搖桿往左是「左轉 +」，每顆按鍵名稱都對。Ctrl-C 離開。沒反應就先按搖桿中間的 Xbox 鍵連線。**不對就停，不要往下做。**

**0-4【小白 終端 1】CPU 固定最高速**
```bash
sudo jetson_clocks && echo "好了"
```

---

## 1. 平常的功能還能用嗎（policy 不開）

**1-1 先把馬達電源關 5 秒再開**（機器人掛著）。小白的指令紀錄裡有人把腿設成 P 380、D 500，馬達斷電才會回到 800、0；`base` 是照 800、0 訓練的，**這步不能省**。

**【小白 終端 1】主程式**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test07/launch.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」、「✅ 搖桿…」，「腰（9）的增益 P 380、D 500」，而且**沒有**「沒有 …kid_robot.ini」。

**1-2【小白 終端 2】網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test07/web.log
```

**1-3【實驗室電腦】開動作頁、走路頁、影像頁、RL 頁**
```bash
for p in MotionControlInterface WalkingInterface ImageProcessInterface RLWalking; do xdg-open http://192.168.1.58:8000/hurocup_interface/$p.html; sleep 1; done
```

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 影像頁 | 有畫面 | |
| 2 | 動作頁開全部扭力 → stand → 放到地上，吊繩放鬆，手扶著 | 跟平常一樣站好 | |
| 3 | 執行一個平常用的動作，再回 stand；再執行一個**腰會轉的** | 跟平常一樣，腰轉得到位 | |
| 4 | 走路頁按 IMU reset，扶著把機器人**往前傾**一點 | Pitch 的正負跟平常一樣 | |
| 5 | 走路頁原地踏步幾秒，停 | 跟平常一樣 | |

## 2. 新的 RL 頁＋鍵盤

先點一下頁面空白處，鍵盤才有作用。

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 看頁面 | 背景是彩色、左上 Connected、電壓跟電池差不到 0.3 V | |
| 2 | 選 `base`，按 ON | 約 4 秒後「policy 控制中」，沒有自己走 | |
| 3 | 手離開站 30 秒，**看腰** | 上半身沒有左右小幅晃 | |
| 4 | Start，然後 W 兩下，走 5 秒 | 往前走，「目前」的 X 變 0.10 | |
| 5 | R，再 S 兩下，走 5 秒 | 後退 | |
| 6 | R，A 一下走 5 秒；R，D 一下走 5 秒 | 左移、右移 | |
| 7 | R，Q 三下轉 5 秒；R，E 三下轉 5 秒 | 左轉、右轉 | |
| 8 | 空白鍵 | 停下、站穩 | |
| 9 | OFF | 回 stand | |

## 3. 搖桿

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | **沒按 Y**，推左搖桿 | 不動 | |
| 2 | 放開，按 Y | 約 4 秒站好 | |
| 3 | 推：前、後、左、右、左轉、右轉，每個約 5 秒，放開 | 方向都對，放開就停；RL 頁的「目前」跟著變 | |
| 4 | 前進中按 A，左搖桿**繼續推著** | 停下，沒有再走 | |
| 5 | 放開搖桿，按 B，**不要按別的** | 前進 8 秒自己停 | |
| 6 | 按 X 鍵 | 回 stand | |

## 4. 換 policy、手停在原地

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | RL 頁開 `base`，W 兩下、Start，走著直接選 `t_test`、按 ON | 停下 → 回 stand → 站低一點，沒有自己走 | |
| 2 | 選 `t_full`、按 ON | Joints 變成「手、腰、腿」，兩手慢慢擺 | |
| 3 | 按 OFF | 手和腿都回 stand | |

**4-2【小白 終端 3】手停在原地**（站在 stand、policy 關著。每一步按 Enter 才做）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test07 && script -q -c "ros2 run strategy rl_test hold" ~/rl_test07/hold.txt
```

| 步 | 要看到 | 正常？ |
|---|---|---|
| 1、2 | 站好；兩手往前抬約 18° 停住 | |
| 3 換成 `base` | 手**完全沒有動** | |
| 4 關 policy | 腿回 stand，手還是停在前面 | |
| 5 stand | 手慢慢放下，沒有跳；最後印「全部完成」 | |

## 5. 策略 API（加開 YOLO）

**5-1【小白 終端 4】YOLO**，等影像頁有畫面
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~ && PYTHONUNBUFFERED=1 ros2 run strategy sp_yolo 2>&1 | tee ~/rl_test07/yolo.log
```

**5-2【小白 終端 3】測試策略**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test07 && script -q -c "ros2 run strategy rl_test" ~/rl_test07/rl_test.txt
```
要看到：每一步都正常，最後印「全部完成」。正常？＿＿＿

---

## 6. 收尾
**6-1** 扶住，動作頁關全部扭力。終端 4、1 按 Ctrl-C，等終端 1 印「迴圈時間紀錄」；終端 2 按 Ctrl-C；最後關馬達電源。

**6-2【小白 終端 1】看迴圈時間**
```bash
python3 ~/rl_test07/loop_summary.py $(find ~/rl_control_logs -name 'loop_*.npz' -newer ~/rl_test07/build.log) 2>&1 | tee ~/rl_test07/loop.txt
```

**6-3【實驗室電腦】拉回來**（會對 md5，列出可以刪的，還不會刪）
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.58 t07_shiro 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl07_pull.log
```

**6-4【實驗室電腦】刪掉小白上已經拉回來的**（看過上面的清單再貼）
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.58 t07_shiro --delete 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl07_delete.log
```
然後跟 Claude 說「07 跑完了」，不正常的那幾格一起說。

## 怎樣算過
- 第 1～5 節都正常，policy 沒有自己停掉。
- 迴圈時間 POLICY：99% < 15 ms（小黑 06 是 12.6 ms）。
- 站著時的左右晃：log 的 yaw 角速度 sd ≤ 0.08 rad/s（小白以前 0.01～0.08，本來就比小黑小）。

| 結果 | 下一步 |
|---|---|
| 全過 | 兩台都驗證完。要不要合併回 `ros2_kid` 等使用者說 |
| 第 1 節就不正常 | 停，不開 policy。把 `launch.log` 給 Claude；小白照樣用原本的 `~/ros2_kid` |
| 腰還是晃，或腰轉不到位 | 記下是哪個動作、policy 開著還是關著。`config/kid.yaml` 的 `waist_pd` 設 `[800, 0]` 就是原本的樣子 |
| 4-2 手有掉下來或跳 | 按搖桿 A、扶住，記下是第幾步；其他照測 |

## 結果
**12-28 21:04 第一次跑到 5-2 第 2 步中斷。** 不是 policy 停掉，是 `rl_test` 停下後只等 5 秒站穩就放棄（架構早就改 12 秒，這支漏改）。已改成 15 秒，並印出幾秒站穩。
- 那次停下後自己重踏 4 次，7.9 秒才站穩（策略結束後 `policy_node` 自己等到站穩、腿回 stand），身體轉了約 36°。觸發的是「站著被推自動踏步」：剛停下還在晃，被當成有人推。小黑 06 也有兩次（7.3、9.1 秒），模擬 4/128 次超過 5 秒，是 `base` 這顆模型的已知現象。小白其他能看到站穩的停下都是 1.4～2.2 秒。
- 手停在原地（4-2）：換 `base` 前後 1、5 號的刻度一樣（2831、1222），沒動。
- 站著的 yaw 角速度 sd 0.01～0.04 rad/s（要 ≤ 0.08）；POLICY 迴圈 99% 12.0～14.2 ms（要 < 15）。
- 網頁那段 21:00:48 前進 0.30＋橫移 0.10 時傾角到過 21.7°，約 1 秒內自己回正。原因要問使用者（有沒有人推／扶、絆到）。
- 沒測到：4 節的 `t_test`；3 節第 5 項 B 只走 1.2 秒就按了 A。

**12-28 22:05 重跑 5-2：全部完成。** 使用者：「走路還是會卡」（哪一段卡還沒確認）。查過的：
- 迴圈：POLICY 99% 12.9 ms，只有 1 圈慢到 37 ms，不是程式卡。晚上投球那兩段最慢 88 ms 是馬達斷電讀不到，沒有在走路。
- 腿的 12 顆都跟得上目標，誤差跟小黑差不多，沒有哪顆卡住。前進時身體角速度小白 0.72～0.80 rad/s、小黑 06 0.64（小黑腰設 380／500 那次是 0.72）；12-26 小白腰鬆掉時是 1.75。
- **最可疑：停下後「站住約 0.5 秒 → 又踏 1 秒」重複。** 兩次 `rl_test` 的 14 次站立有 8 次又踏起來，網頁和搖桿那段 8 次都沒有；小黑 06 是 21 次裡 7 次。
  - 觸發的是 A4 `push_early`（「偏離平常站姿＋0.15 秒後的預測」> 2.5°）。當時實際傾角多在 2° 以內，沒有人推。
  - 原因推測：進站立時「平常站姿」從 0° 開始算，但平常就前傾約 1～1.5°，剩的餘裕只有約 1°，0.5 秒寬限一過就超過。數字用 `obs` 重算的，還沒改、沒在模擬試。

**12-28 晚上，使用者查到：小白有螺絲沒鎖緊，而且有刻度歪掉。** 07 的走路感覺（卡、比小黑晃一點）可能有一部分是這個造成的，修好要再走一次。停下重踏小黑也有，跟這個無關。
