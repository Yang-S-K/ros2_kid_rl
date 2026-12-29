# 整合測試 03：用 policy_node 取代 driver_node（小黑 192.168.1.59，2026-12-25 寫，週一 12-28 測）

**為什麼：** 之後 RL 走路要跟平常的系統一起開，馬達就要改由 `policy_node` 控制。這次**只把它當 driver 用**，確認 motion、傳統走路、頭、扭力、網頁都跟原本一樣，而且夠快。
**這次不開 RL**，機器人不會用 policy 走路。

**第一次上機的東西：** `rl_control` 套件（`policy_node`）、改過的 `camera.launch.py`。
**電腦上已經測過：** 用假馬達接真的 motion 和傳統走路，兩種 driver 讓馬達收到的目標完全一樣；斷電、拔 USB 也測過。真的馬達、真的傳輸時間還沒測過。

**有問題隨時退回原本的 driver：** launch 指令最後加 `driver:=classic`，其他不變。

⚠️ **全程掛吊繩（放鬆），一個人在旁邊扶。** 緊急停止 = 關馬達電源。
⚠️ 網頁只能用文件裡的網址開，平常的書籤會連到小白。
⚠️ 不要再跑 01 的 `use_own_params.sh`，小黑上那份是舊的，會刪掉 policy 資料夾。

照順序貼，不用改內容。

---

## 0. 準備

**0-1** 先問小黑有沒有人在用。

**0-2【實驗室電腦】看會更新哪些檔**（只看，不會傳）
```bash
{ cd ~/ros2_kid_rl && rsync -rcni -R --exclude __pycache__ src/rl_control src/usb_cam/launch/camera.launch.py src/strategy/strategy/Parameter/policy iclab@192.168.1.59:ros2_kid_rl/ && echo "=== 小黑現在的 launch 跟新的差在哪" && ssh iclab@192.168.1.59 cat ros2_kid_rl/src/usb_cam/launch/camera.launch.py | diff - src/usb_cam/launch/camera.launch.py; } 2>&1 | tee ~/kid_59_rl03_check.log
```
差異裡**以 `<` 開頭的只能有 2 行**（`from launch.actions import GroupAction` 和 `+ [driver_node, walking_node, …`）。有更多 `<`，就是小黑上有人改過，停下來問 Claude。

**0-3【實驗室電腦】傳過去**
```bash
{ cd ~/ros2_kid_rl && rsync -a -R --info=stats1 --exclude __pycache__ src/rl_control src/usb_cam/launch/camera.launch.py src/strategy/strategy/Parameter/policy iclab@192.168.1.59:ros2_kid_rl/ && rsync -a --exclude __pycache__ ~/isaac_projects/rl_control/test03/ iclab@192.168.1.59:rl_test03/ && echo "傳好了"; } 2>&1 | tee ~/kid_59_rl03_push.log
```

**0-4【小黑 終端 1】編譯，檢查能不能載入**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { colcon build --symlink-install --packages-select rl_control && source install/setup.bash && ros2 run rl_control check_policy base; ros2 launch usb_cam camera.launch.py --show-args | grep -A2 driver; pgrep -af "driver_node|policy_node|walking_node|usb_cam_node|ros2 launch|http.server" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test03/build.log
```
要看到 `1 package finished`、`✅ base`、`'driver'`、「沒有在跑」。

---

## 1. 跟原本一樣嗎

**1-1【小黑 終端 1】開主程式**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test03/launch_1.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」、`USB latency_timer = 1 ms`。**latency 不是 1 就先停**，跟 Claude 說。

**1-2【小黑 終端 2】提供網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test03/web.log
```

**1-3【實驗室電腦】開網頁**，先確認上面的 IP 是 `192.168.1.59`
```bash
xdg-open http://192.168.1.59:8000/hurocup_interface/index.html
```

**1-4 一項一項做**

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 動作頁開全部扭力 | 不會跳一下，扭力燈全亮 | |
| 2 | 按 stand | 跟平常一樣站好 | |
| 3 | 播一個只動手的動作 | 跟平常一樣 | |
| 4 | 影像頁轉頭（左右、上下） | 跟平常一樣 | |
| 5 | 網頁單獨關右手一顆扭力，再開 | 只有那顆鬆掉，開的時候不跳 | |
| 6 | 走路頁：原地踏步 10 秒 | **跟平常比，有沒有比較晃、比較慢** | |
| 7 | 走路頁：前進、左轉、右轉各 10 秒，停 | 同上 | |
| 8 | 走路頁的延遲表 | 有數字，三個埠都在 | |

**1-5【小黑 終端 3】電壓**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && { timeout 6 ros2 topic echo /battery_voltage; timeout 5 ros2 topic echo --once /policy/state; } 2>&1 | tee ~/rl_test03/volt.txt
```
電壓跟電池差不到 0.3 V；state 是 `MOTION`。

## 2. 重開、斷線、斷電

**2-1 站著重開：** 機器人站著、扭力開著，終端 1 按 Ctrl-C，等 3 秒，再貼一次 1-1（紀錄檔會蓋掉，沒關係）。
要看到：整個過程**不會軟掉、不會動**，重開後按 stand 正常。

**2-2 拔線：** 站著時拔掉頭那條 USB（P2），等 3 秒插回去。
要看到：身體不受影響；終端 1 印「重連成功」；之後可以轉頭。

**2-3 斷電：** ⚠️ **先扶好或讓吊繩吃力。** 關馬達電源，等 3 秒，再開。
要看到：**機器人不會自己動、不會自己出力**，網頁扭力燈變成關。然後網頁開扭力、按 stand，要正常站起來。

| | 2-1 | 2-2 | 2-3 |
|---|---|---|---|
| 正常？ | | | |

**2-4** 扶住，網頁關扭力，終端 1 按 Ctrl-C，等到印「迴圈時間紀錄」。

**2-5【小黑 終端 3】看迴圈時間**
```bash
python3 ~/rl_test03/loop_summary.py $(ls -t ~/rl_control_logs/loop_*.npz | head -2) 2>&1 | tee ~/rl_test03/loop_normal.txt
```

## 3. CPU 固定最高速，再量一次

**3-1【小黑 終端 3】**（會問密碼；重開機就恢復）
```bash
{ sudo jetson_clocks && sudo jetson_clocks --show | grep -i "cpu"; } 2>&1 | tee ~/rl_test03/clocks.log
```
**3-2** 貼 1-1 開主程式 → 開扭力、stand → 原地踏步 10 秒、前進 10 秒 → 站 20 秒 → 關扭力 → Ctrl-C。

**3-3【小黑 終端 3】**
```bash
python3 ~/rl_test03/loop_summary.py 2>&1 | tee ~/rl_test03/loop_maxclk.txt
```

## 4. 收尾
**4-1** 關網頁、終端 2 按 Ctrl-C、關馬達電源。

**4-2【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t03_kuro && { rsync -av iclab@192.168.1.59:rl_test03/ ~/isaac_projects/rl_control/real_logs/t03_kuro/ && rsync -av iclab@192.168.1.59:rl_control_logs/ ~/isaac_projects/rl_control/real_logs/t03_kuro/loops/; } 2>&1 | tee ~/kid_59_rl03_pull.log
```
然後跟 Claude 說「03 跑完了」，把上面兩張表的結果一起說。

## 5. 順便：更新單獨跑 RL 的 launch（跟上面無關，兩台都要）
`kid_rl_ws` 的 `policy_v3.launch.py` 加了單執行緒設定，之後不用自己打 `OPENBLAS_NUM_THREADS=1`。

**5-1【實驗室電腦】先看兩台現在的檔**（要更新的那台要開機；沒開的會顯示連不上，之後再做）
```bash
for h in 59 58; do echo "=== .$h"; ssh -o ConnectTimeout=5 iclab@192.168.1.$h cat kid_rl_ws/src/rl_deploy/launch/policy_v3.launch.py > /tmp/pv3_$h.py && diff /tmp/pv3_$h.py ~/kid_rl_ws/src/rl_deploy/launch/policy_v3.launch.py; done 2>&1 | tee ~/kid_pv3_check.log
```
每台**以 `<` 開頭的只能有 1 行**（`parameters=[cfg, over])]`）。更多就不要傳那台，問 Claude。

**5-2【實驗室電腦】傳小黑**
```bash
{ scp ~/kid_rl_ws/src/rl_deploy/launch/policy_v3.launch.py iclab@192.168.1.59:kid_rl_ws/src/rl_deploy/launch/ && ssh iclab@192.168.1.59 'source /opt/ros/humble/setup.bash; cd ~/kid_rl_ws && colcon build --symlink-install --packages-select rl_deploy && grep -c OPENBLAS install/rl_deploy/share/rl_deploy/launch/policy_v3.launch.py'; } 2>&1 | tee ~/kid_59_pv3_push.log
```
**5-3【實驗室電腦】傳小白**（先問有沒有人在用）
```bash
{ scp ~/kid_rl_ws/src/rl_deploy/launch/policy_v3.launch.py iclab@192.168.1.58:kid_rl_ws/src/rl_deploy/launch/ && ssh iclab@192.168.1.58 'source /opt/ros/humble/setup.bash; cd ~/kid_rl_ws && colcon build --symlink-install --packages-select rl_deploy && grep -c OPENBLAS install/rl_deploy/share/rl_deploy/launch/policy_v3.launch.py'; } 2>&1 | tee ~/kid_58_pv3_push.log
```
最後一行要是 `1`。

## 怎樣算過
- 第 1、2 節全部正常。
- 迴圈時間 MOTION 是 ✅：99% < 15 ms，而且沒有連續 3 圈以上超過 20 ms。（2-2、2-3 拔線、斷電那幾秒會有慢的圈，只看有沒有恢復。）

| | 對照 | 這次預期 |
|---|---|---|
| 一整圈中位 | driver_node 約 11.4 ms（12-21）；RL 單獨跑 7.5 ms（REAL_TEST_02，走路時沒讀手和頭） | 沒有預測值，就是要量這個 |
| 傳統走路 | — | 目標一樣，但會晚約一次讀取的時間（約 7 ms）才送出，因為改成先讀再寫。應該感覺不出來，**有感覺就記下來** |

| 結果 | 下一步 |
|---|---|
| 全過 | 04：同一套系統開 RL policy（先吊著） |
| 走路感覺不同 | 用 `driver:=classic` 走同樣的動作比一次 |
| 時間沒過、固定最高速後過了 | 把 `jetson_clocks` 設成開機自動執行 |

---

## 結果（12-26 小黑，21:00～21:03）

**迴圈時間過關。**

| | 圈數 | 中位 | 99% | 最大 | 超過 20 ms |
|---|---|---|---|---|---|
| 一般（第 1 次開機，160 秒） | 7991 | 10.8 | 13.3 | 15.8 | 0 |
| 重開後，含斷電 | 2202 | 11.2 | 18.0 | 19.1 | 0 |
| 重開後，去掉斷電那 0.6 秒 | 2162 | 11.2 | 13.8 | 14.7 | 0 |
| CPU 固定最高速 | 1647 | 8.7 | 10.9 | 12.5 | 0 |

- `loop_normal.txt` 的 ❌ 只來自斷電那 31 圈（讀不到馬達，等到逾時），不是平常慢。
- 按「全部扭力」開關時，下一圈會晚約 20 ms（每次 1 圈，共 5 次）。沒有影響。
- 對照 `driver_node` 中位約 11.4 ms（12-21），差不多。
- 23 顆馬達每次開機都找齊；USB latency 都是 1 ms；電壓 15.0 V。
- **2-1 站著重開**：重開後讀到 23 顆扭力都還開著，沒有洩力。
- **2-3 斷電**：約 0.6 秒後讀回來，之後扭力是關的，沒有自己出力，按開扭力和 stand 才動。
- **2-2 拔 P2**：三次開機的 log 都沒有斷線、重連紀錄 → 應該沒做，移到 REAL_TEST_04 補。
- 走路共 4 段，5、5、1.5、3 秒，比文件寫的短。
- `/policy/state` 沒錄到（`ros2 topic echo` 自己出錯，不是 `policy_node` 的問題），04 的網頁會看到。
- `launch_1.log` 只剩最後一次開機；前兩次從小黑的 `~/.ros/log` 補拉到 `real_logs/t03_kuro/`。
- 第 1、2 節：使用者回報都正常（拔 P2 沒有紀錄，仍在 04 補）。

下一步：`REAL_TEST_04.md`。
