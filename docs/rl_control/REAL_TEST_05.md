# 整合測試 05：USB 斷線會不會安全停、加開 YOLO 夠不夠快（小黑 192.168.1.59，2026-12-26 寫，約 20 分鐘）

**為什麼：** 04 發現 IMU 斷線後 policy 不會停，已經修好。這次確認真的會停，再加開 YOLO 量時間。
**第一次上機的東西：** 修好的 `policy_node`、`switch.py`，和 `usb_off.sh`。
**不用拆機器人：** `usb_off.sh` 用軟體斷開一個 USB 裝置 3 秒再接回，效果跟拔線一樣。它只在假的裝置上測過。
**模型：** 還是 WB2。

⚠️ **全程掛吊繩（放鬆），一個人在旁邊扶。** 快倒了就扶住、關馬達電源。
⚠️ **斷 IMU 只在站著的時候做，走路時不要做。** 模擬裡走到一半停掉，大約一半會倒。
⚠️ 網頁只能用文件裡的網址開。

---

## 0. 準備

**0-1【實驗室電腦】看會更新哪些檔**（只看，不會傳）
```bash
{ cd ~/ros2_kid_rl && rsync -rcni -R --exclude __pycache__ src/rl_control iclab@192.168.1.59:ros2_kid_rl/ && echo "=== switch.py" && ssh iclab@192.168.1.59 cat ros2_kid_rl/src/motionpackage/motionpackage/switch.py | diff - ~/isaac_projects/rl_control/test05/switch.py; } 2>&1 | tee ~/kid_59_rl05_check.log
```
上半要剛好 4 個檔：`policy_node.py`、`kid.py`、`test_node.py`、`test_system.py`。下半**以 `<` 開頭的只能有 1 行**（`self._ser = serial.Serial(self.port…`）。不一樣就停下來問 Claude。

**0-2【實驗室電腦】傳過去**
```bash
{ cd ~/ros2_kid_rl && rsync -a -R --info=stats1 --exclude __pycache__ src/rl_control iclab@192.168.1.59:ros2_kid_rl/ && rsync -a ~/isaac_projects/rl_control/test05/switch.py iclab@192.168.1.59:ros2_kid_rl/src/motionpackage/motionpackage/switch.py && rsync -a ~/isaac_projects/rl_control/test05/ iclab@192.168.1.59:rl_test05/ && echo "傳好了"; } 2>&1 | tee ~/kid_59_rl05_push.log
```

**0-3【小黑 終端 1】編譯、檢查**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { colcon build --symlink-install --packages-select rl_control motionpackage && source install/setup.bash && ros2 run rl_control check_policy base; grep -n "'yaw', 'pitch', 'roll'" src/motionpackage/motionpackage/switch.py; ls /dev/video0 /dev/ttyACM* /dev/U2D2_*; pgrep -af "driver_node|policy_node|walking_node|usb_cam_node|sp_yolo|ros2 launch|http.server" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test05/build.log
```
要看到 `2 packages finished`、`✅ base`、`[-y, -p, -r]`、`/dev/video0`、`/dev/ttyACM0`、三個 `U2D2`、「沒有在跑」。
**少 `/dev/video0`（相機）就先重開機。**

**0-4【小黑 終端 1】CPU 固定最高速**
```bash
sudo jetson_clocks && echo "好了"
```

---

## 1. 開起來

**1-1【小黑 終端 1】主程式**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test05/launch.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」。

**1-2【小黑 終端 2】網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test05/web.log
```

**1-3【實驗室電腦】開動作頁、RL 頁、影像頁**
```bash
for p in MotionControlInterface RLWalking ImageProcessInterface; do xdg-open http://192.168.1.59:8000/hurocup_interface/$p.html; sleep 1; done
```

**1-4** 動作頁開全部扭力 → 按 stand → 放到地上，吊繩放鬆，手扶著。

---

## 2. policy 站著時斷線

**2-1 斷頭的 USB（P2）：** RL 頁「開 policy」，等「停，站穩」。然後【小黑 終端 3】（會問密碼）
```bash
sudo bash ~/rl_test05/usb_off.sh P2 2>&1 | tee ~/rl_test05/usb_p2.txt
```
要看到：機器人**照樣站著**，RL 頁還是「policy 控制中」；終端 1 印「U2D2_P2 重連成功，2 顆馬達」；之後影像頁可以轉頭。　正常？＿＿＿

**2-2 斷 IMU：** policy 繼續開著、站穩，**手扶好**。【小黑 終端 3】
```bash
sudo bash ~/rl_test05/usb_off.sh imu 2>&1 | tee ~/rl_test05/usb_imu.txt
```

| 要看到 | 正常？ |
|---|---|
| RL 頁馬上變成「回 stand 中」，紅字寫「IMU 沒資料」 | |
| 腿約 3 秒慢慢回 stand，沒有倒 | |
| 終端 1 印「[IMU] 斷線…重新連線中」 | |

**如果 policy 沒有停，就在 RL 頁按「關 policy」，後面不要做，跳到第 5 節。**

**2-3 IMU 有沒有接回來：** 等 5 秒，RL 頁再「開 policy」，等站穩。原地踏步 5 秒，按空白鍵，關 policy。
正常進場、踏步？＿＿＿（開不起來就記下紅字）

---

## 3. 加開 YOLO 走路

**3-1【小黑 終端 3】YOLO**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~ && PYTHONUNBUFFERED=1 ~/yolo_env/bin/python3 -m strategy.sp.sp_yolo_node --ros-args -p model_path:=$HOME/ros2_kid/src/strategy/strategy/sp/best11.engine 2>&1 | tee ~/rl_test05/yolo.log
```
等它載完模型、影像頁有畫面。

**3-2** RL 頁「開 policy」，站 20 秒。然後走這三段，每段走完按空白鍵、等站穩：
原地踏步 10 秒 → 前進 0.1 約 10 秒 → 左轉 0.5 約 5 秒。最後「關 policy」。
有沒有比沒開 YOLO 時晃？＿＿＿

**3-3** 終端 3 按 Ctrl-C 關 YOLO。

---

## 4. 拔整個 hub（policy 關著）
04 插回後，紀錄顯示 23 顆馬達的扭力都是關的，不確定原因，這次確認。

機器人站在 stand、扭力開著、policy 關著，**手扶好**。拔掉整個 hub，等 3 秒插回去。**這段不要關馬達電源，也不要按網頁。** 等 1 分鐘（上次有一個埠花了 48 秒才回來）。

| 要看到 | 正常？ |
|---|---|
| 拔的時候機器人沒有軟掉 | |
| 插回後沒有軟掉、沒有自己動 | |
| 終端 1 三個埠都印「重連成功」 | |
| 動作頁扭力燈是亮的 | |

相機可能接不回來，04 也這樣，不用管。

---

## 5. 收尾
**5-1** 扶住，動作頁關扭力。**終端 1 先按 Ctrl-C，等到印「迴圈時間紀錄」**，終端 2 再按 Ctrl-C，最後關馬達電源。

**5-2【小黑 終端 3】看迴圈時間**（一定要在 5-1 之後）
```bash
python3 ~/rl_test05/loop_summary.py $(find ~/rl_control_logs -name 'loop_*.npz' -newer ~/rl_test05/build.log) 2>&1 | tee ~/rl_test05/loop.txt
```

**5-3【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t05_kuro/records && { rsync -av iclab@192.168.1.59:rl_test05/ ~/isaac_projects/rl_control/real_logs/t05_kuro/ && rsync -av iclab@192.168.1.59:rl_control_logs/ ~/isaac_projects/rl_control/real_logs/t05_kuro/records/; } 2>&1 | tee ~/kid_59_rl05_pull.log
```
然後跟 Claude 說「05 跑完了」，把表格結果一起說。

## 怎樣算過
- 第 2 節全部正常，特別是 2-2。
- 迴圈時間 POLICY：99% < 15 ms，沒有連續 3 圈以上超過 20 ms。斷線那幾秒可能有慢的圈，Claude 會分開看。

| | 04（沒開 YOLO） | 05 預期（開 YOLO） |
|---|---|---|
| policy 開著，99% | 12.7 ms | 沒有預測值，就是要量這個 |

| 結果 | 下一步 |
|---|---|
| 全過 | 小黑這邊的整合先告一段落；REAL_TEST_28 選出模型後換 `base` 再測 |
| 2-2 沒停 | 不能再開 RL 走路，先修 |
| YOLO 讓時間沒過 | 調整 YOLO 的頻率或 CPU 分配 |

---

## 結果（12-26 小黑，22:26～22:31）→ 過

使用者：除了第 4 節沒做，其他都正常。

| 項目 | 結果 |
|---|---|
| 2-1 斷 P2 | 做了 2 次（policy 關、開各 1 次），都自動重連、印「重連成功」；policy 沒受影響 |
| 2-2 斷 IMU | **斷線後 0.23 秒 policy 停掉**，3.5 秒回到 stand，沒倒 |
| 2-3 IMU 接回來 | 自動重連，之後開 policy、踏步、走路正常 |
| 3 開 YOLO 走路 | 原地 10 秒、前 0.1、左轉 0.5（實際約 0.48 rad/s），最大傾斜 7.1°，沒倒。YOLO 約 30 fps |

**迴圈時間**（重開機後沒有再跑 `jetson_clocks`，CPU 會自動降速，所以這是比較嚴格的條件）：

| | 中位 | 99% | 最大 | 超過 20 ms |
|---|---|---|---|---|
| policy 關著 | 10.4 | 13.1 | 18.0 | 0／6822 圈 |
| policy 開著（多數時間有開 YOLO） | 11.4 | 14.1 | 46.9 | 1／3383 圈 |
| 退場 | 10.4 | 15.9 | 21.3 | 2／350 圈（不連續） |

- 門檻 99% < 15 ms，policy 開著時過，但只剩約 1 ms。比賽時建議固定 CPU 最高速。
- 46.9 ms 那圈卡在發布 topic（36 ms），04 也有一次類似的（23 ms），都只有單獨一圈，原因不明。
- 前進 0.1 的最後 2 秒，方向突然偏了約 15°（前 5 秒只偏 5°）。04 同樣走法沒有。可能是被繩子或手帶到，未確認。

**第 4 節（拔 hub）不用做了：** 04 的迴圈紀錄後來拿到了。插回 hub、馬達都讀得到之後，21:22:41 三個埠同時約 2 秒讀不到馬達，跟 03 斷電的樣子一樣 → 那時馬達電源關過，所以我 21:23 看到扭力全關。沒有證據顯示拔 hub 會讓馬達洩力。

