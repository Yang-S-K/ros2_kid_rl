# 整合測試 01（小黑版）：複本能不能用、全部一起開時 RL 迴圈夠不夠快（小黑 192.168.1.59，2026-12-24 寫）

**為什麼：** 之後要把 RL 走路併進 `camera.launch.py`。寫程式前先確認兩件事：
1. 複本 `~/ros2_kid_rl` 開得起來，而且存檔不會寫到原本的 `~/ros2_kid`。
2. 相機、影像、網頁、YOLO 都開著時，RL 每圈來不來得及跑完（每圈額度 20 ms）。

**為什麼用小黑：** 小白有人在用。小黑只開 RL 時跟小白幾乎一樣快（中位 5.7、99% 約 10 ms），結果有參考價值。小白版在 `REAL_TEST_01_WHITE.md`。

**這次第一次上機的東西：** 複本 `ros2_kid_rl`、`rl_load.launch.py`（只開不碰馬達的節點）。
**沒有新的：** 用小黑上原本就有的 WH 模型和 RL 程式，`kid_rl_ws` 不更新。

**小黑跟小白不一樣的地方**（指令都已經處理好，照貼就對）
- **網頁預設會連到小白。** 所以網頁由小黑自己提供，只能用文件裡的網址開。平常的書籤**不要開**，會動到小白。
- **站姿、動作、IMU 程式**：複本是從小白來的，站姿不同，IMU 的 pitch／roll 正負號也相反。第 0-6 步會換成小黑自己的。沒做這步不能開扭力。
- **零點校正表**用小黑自己的 `kid59_tick_offset.json`。
- **YOLO** 裝在 `~/yolo_env`，模型檔也用小黑自己的。
- **P2 接的是頭（ID 22、23）**。第 1 節要轉頭，插著；第 2 節 RL 用不到頭，拔掉，因為 12-22 它一直斷線，每次會讓迴圈卡 20～85 ms，還曾把腿和手那兩條一起拖斷。

⚠️ **全程掛吊繩（放鬆，不要拉著它），一個人在旁邊扶。** 電池充飽。
⚠️ **緊急停止 = 關馬達電源。** RL 走路時先按 □；L1＋R1＋Create 按 1 秒會關扭力，要先扶住。
⚠️ 第 1 節和第 2 節**不能同時開**，會搶馬達。

每個指令上面都寫了在哪台打。照順序貼，不用改內容。

---

## 0. 準備

**0-1** 先問小黑有沒有人在用（12-24 下午有人在上面調短跑）。

**0-2、0-3 檢查小黑：✅ 都做完了**（12-24 19:58～20:06）
空間 52 GB，IMU、相機、WH 模型都在，自動更新已關，沒有別的程式在跑。馬達 23 顆都在（P1、P3 共 21 顆，頭 22、23 在 P2），電壓 15.7～15.9 V。`HWerr` 是 1 不用管，是電池剛充飽、超過 16.0 V 時留下的記號。
**P2 現在先插著。**

**0-4【實驗室電腦】把複本和小工具傳過去**
```bash
{ rsync -a --info=stats1 --exclude .git --exclude __pycache__ --exclude venv --exclude snap --exclude '*.whl' ~/ros2_kid_rl/ iclab@192.168.1.59:ros2_kid_rl/ && rsync -a --info=stats1 --exclude __pycache__ ~/isaac_projects/rl_control/test01/ iclab@192.168.1.59:rl_test01/; } 2>&1 | tee ~/kid_59_rl01_push.log
```

**0-5【實驗室電腦】確認傳過去的內容一樣**
```bash
{ rsync -rcni --exclude .git --exclude __pycache__ --exclude venv --exclude snap --exclude '*.whl' ~/ros2_kid_rl/ iclab@192.168.1.59:ros2_kid_rl/ && rsync -rcni --exclude __pycache__ ~/isaac_projects/rl_control/test01/ iclab@192.168.1.59:rl_test01/ && echo "比對完成"; } 2>&1 | tee ~/kid_59_rl01_verify.log
```
只看到「比對完成」就對了。上面有列出檔名就停下來問 Claude。

**0-6【小黑】把複本的站姿、動作和 IMU 程式換成小黑自己的** ⚠️ **不能跳過**
```bash
bash ~/rl_test01/use_own_params.sh 2>&1 | tee ~/rl_test01/own_params.log
```
最後一定要看到「✅ 複本現在用這台自己的站姿、動作和 IMU 程式」，上面那行是 `[-y, -p, -r]`。沒有就停。

**0-7【小黑】編譯複本**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && colcon build --symlink-install 2>&1 | tee ~/rl_test01/build.log
```
最後要看到 `7 packages finished`，沒有 `failed`。`stderr output` 的警告不用管。

---

## 1. 複本能用嗎

**1-1【小黑 終端 1】做時間記號，然後開複本的主程式**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && touch ~/rl_test01/mark1 && sleep 1 && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test01/part1_launch.log
```

**1-2【小黑 終端 2】提供網頁，開著不要關**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test01/web.log
```

**1-3【實驗室電腦】開網頁**
```bash
xdg-open http://192.168.1.59:8000/hurocup_interface/index.html
```
⚠️ **先看網頁上的 IP 是不是 `192.168.1.59`。是 `.58` 就馬上關掉網頁**，那是小白。

**1-4 功能**

| 做什麼 | 正常？ |
|---|---|
| 影像頁有畫面，而且是小黑看到的東西 | |
| 掛好吊繩 → 動作頁開扭力、按 stand，站好 | |
| 轉頭 | |
| 走路頁：原地踏步幾秒，停 | |

**1-5 扶住機器人，網頁關扭力。** 後面的存檔都在關扭力時做，機器人不會動。

**1-6 存檔：四個都做，數值都不要改**

| 頁面 | 按什麼 | 完成 |
|---|---|---|
| 走路頁 | Send Gait（送出後會自動存檔） | |
| 影像頁 | 色模的 Save | |
| 影像頁 | Camera Save | |
| 動作頁 | ReadStand → 取消勾選 Locked Stand → SaveStand → Yes | |

**1-7【小黑 終端 3】看存檔寫到哪裡**
```bash
{ echo "=== 原本那包（下面要是空的）"; find ~/ros2_kid -newer ~/rl_test01/mark1 -type f -not -path '*/.git/*' -not -path '*/__pycache__/*'; echo "=== 複本（要有剛才存的檔）"; find ~/ros2_kid_rl/src -newer ~/rl_test01/mark1 -type f -not -path '*/__pycache__/*'; echo "=== 結束"; } 2>&1 | tee ~/rl_test01/part1_saved.txt
```
- **「原本那包」下面一定要是空的。** 有列出檔案就停下來，把結果給 Claude。
- 「複本」要有 `WalkingParameter.ini`、`hsv.ini`、`CameraSet.ini`、`stand.ini`、`29.ini`。

**1-8** 關掉所有網頁。終端 1 按 Ctrl-C，等它完全結束。終端 2 的網頁服務留著。

---

## 2. 全部一起開，RL 夠不夠快

一共三輪，RL 從頭到尾不用重開，每輪多加一些程式：

| 輪 | 開著什麼 |
|---|---|
| A | 只有 RL（對照） |
| B | ＋相機、影像、網頁、傳統走路節點（不會動） |
| C | ＋YOLO |

**2-0 拔掉 P2 的 USB 線**（主程式要先關掉，只拔這一條，不用重開機）。然後在【小黑 終端 1】確認沒拔錯：
```bash
{ ls -l /dev/U2D2* /dev/ttyACM* /dev/video0; pgrep -af "driver_node|policy_node|walking_node|ros2 launch" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test01/part2_ports.log
```
要剩 `U2D2_P1`、`U2D2_P3`、`ttyACM0`、`video0`，還有「沒有在跑」。少了 `P1` 或 `P3` 就是拔錯條，插回去再拔另一條。`ttyACM0` 變成 `ttyACM1` 就重開機。
第 2 節頭不會出力，低下去是正常的。

**2-1【小黑 終端 1】RL**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; export KID_TICK_OFFSET=$HOME/kid59_tick_offset.json; source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && source ~/kid_rl_ws/install/setup.bash && cd ~/kid_rl_ws && PYTHONUNBUFFERED=1 ros2 launch rl_deploy policy_v3.launch.py 2>&1 | tee ~/rl_test01/part2_rl.log
```
要看到 `kid_v3_s2WH_5494.npz`、`kid59_tick_offset.json：0 顆`、「馬達共 21/21 顆，齊全」、「就緒（50 Hz）」。校正表的路徑是 `config/tick_offset.json` 就停，那是小白的。

**2-2【小黑 終端 3】PS5 搖桿**（先按 PS 鍵，等燈變恆亮）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; export KID_TICK_OFFSET=$HOME/kid59_tick_offset.json; source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && source ~/kid_rl_ws/install/setup.bash && PYTHONUNBUFFERED=1 ros2 run rl_deploy joy_teleop 2>&1 | tee ~/rl_test01/part2_joy.log
```

**2-3【小黑 終端 4】記錄 CPU、GPU，開著不要關**
```bash
bash ~/rl_test01/record_sys.sh
```

### A 輪：只有 RL
**2-4** 按 Options 站起來，擺正後按 △，扶穩再放手。然後：
1. 站 20 秒。
2. 原地左轉、右轉各 10 秒（速度檔 50%）。
3. 前進 5 秒、停 3 秒，做 4 次。走到底就用轉的回頭。WH 不會後退。
4. 站 20 秒，按 □，等它站好。

**2-5【小黑 終端 5】看結果**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_A.txt
```
看到「⛔ 先不要走」就停下來跟 Claude 說，B、C 輪先不用做。

### B 輪：加上相機、影像、網頁
機器人照樣站著（扭力開著），不用重按 Options。

**2-6【小黑 終端 6】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch ~/rl_test01/rl_load.launch.py 2>&1 | tee ~/rl_test01/part2_load.log
```

**2-7【實驗室電腦】打開影像頁，一直開著**（有人在看畫面才會真的有負擔）
```bash
xdg-open http://192.168.1.59:8000/hurocup_interface/ImageProcessInterface.html
```
要看到小黑的畫面。**這一節不要按網頁上的走路或動作。**

**2-8 先只站著：** 等 10 秒 → 按 △ → 站 30 秒 → 按 □，等它站好。

**2-9【小黑 終端 5】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_B_stand.txt
```
**看到「✅ 可以走」才做 2-10。** 看到「⛔ 先不要走」就跳到 2-12，C 輪也只站著。

**2-10 走：** 按 △，做跟 2-4 一樣的動作，按 □。

**2-11【小黑 終端 5】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_B_walk.txt
```

### C 輪：再加 YOLO
**2-12【小黑 終端 7】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~ && PYTHONUNBUFFERED=1 ~/yolo_env/bin/python3 -m strategy.sp.sp_yolo_node --ros-args -p model_path:=$HOME/ros2_kid/src/strategy/strategy/sp/best11.engine 2>&1 | tee ~/rl_test01/part2_yolo.log
```
等到「預熱完成」，而且沒有一直印「等待影像」。開不起來就把這個終端的字給 Claude，C 輪先跳過。

**2-13 先只站著：** 等 10 秒 → 按 △ → 站 30 秒 → 按 □，等它站好。

**2-14【小黑 終端 5】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_C_stand.txt
```
**看到「✅ 可以走」，而且 B 輪也走過，才做 2-15。** 不然跳到第 3 節。

**2-15 走：** 按 △，做跟 2-4 一樣的動作，按 □。

**2-16【小黑 終端 5】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_C_walk.txt
```

---

## 3. 收尾
**3-1** 扶住機器人，L1＋R1＋Create 按 1 秒關扭力。關掉網頁。終端 1、2、3、4、6、7 都按 Ctrl-C，關馬達電源，把 P2 插回去。

**3-2【小黑 終端 5】把這次的 RL 紀錄放在一起**
```bash
find ~/kid_v3_logs -name '*.npz' -newer ~/rl_test01/mark1 -exec cp -v {} ~/rl_test01/ \; 2>&1 | tee ~/rl_test01/collect.txt
```

**3-3【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t01_kuro && rsync -av iclab@192.168.1.59:rl_test01/ ~/isaac_projects/rl_control/real_logs/t01_kuro/ 2>&1 | tee ~/kid_59_rl01_pull.log
```
然後跟 Claude 說「01 跑完了」。

## 怎樣算過
**第 1 節：** 開得起來，而且原本那包沒有任何檔案被改。

**第 2 節：** C 輪走路的「迴圈時間」是 ✅，也就是：
- 99% 的圈加上讀手臂的 3 ms 之後 < 15 ms。現在的 RL 走路時不讀手臂，之後的 `policy_node` 每圈都要讀，所以先加上去。
- 沒有連續 3 圈以上超過 20 ms。

| | 對照（小黑 12-22，只開 RL、沒受干擾的兩段） | A | B 站 | B 走 | C 站 | C 走 |
|---|---|---|---|---|---|---|
| 一整圈 中位 | 5.7、5.6 ms | | | | | |
| 一整圈 99% | 10.0、10.5 ms | | | | | |
| 加讀手臂後 99%（要 < 15） | 13.0、13.5 ms | | | | | |
| 超過 20 ms 最長連續（要 ≤ 2） | 1、1 圈 | | | | | |
| 最久沒更新 | 37、31 ms | | | | | |

B、C 沒有預測值，以前沒量過，這次就是要量這個。只開 RL 離 15 ms 也只剩 2 ms 左右，**所以 B、C 沒過也不意外**，看哪一輪開始變差就知道是誰在搶：

| 結果 | 代表 |
|---|---|
| A 就沒過 | 小黑有背景程式在搶 CPU 或 USB 又斷線，先處理這個 |
| A 過、B 沒過 | 相機、影像或網頁在搶 |
| B 過、C 沒過 | YOLO 在搶 |
| 全過 | 可以開始寫 `policy_node`；上小白前再用小白版確認一次 |

## 結果（12-24 20:09～20:20，紀錄 `real_logs/t01_kuro/`）
**第 1 節：✅ 過。** 複本編譯 7 個套件都過，主程式和網頁開得起來。四種存檔都寫進複本，原本那包沒有任何檔案被改。1-4 的功能表使用者 12-25 確認全部正常。

**第 2 節：A 過，B、C 沒過，兩輪都只有站著。**

| | A（站＋走） | B 站 | C 站 |
|---|---|---|---|
| 一整圈 中位 | 5.7 ms | 7.6 | 8.7 |
| 一整圈 99% | 10.0 ms | 37.1 | 27.6 |
| 加讀手臂後 99%（要 < 15） | **13.0 ✅** | 40.1 ❌ | 30.6 ❌ |
| 超過 20 ms 最長連續（要 ≤ 2） | 0 圈 | 20 | 5 |
| 最久沒更新 | 27 ms | 81 | 100 |
| 8 顆 CPU 平均使用率 | **94%** | 96% | 98% |
| 其中 RL 程式自己 | **685%**（約 6.9 顆） | 665% | 604% |
| 影像／相機＋網頁影像／YOLO | — | 48%／15%／— | 51%／17%／31% |

- **搶 CPU 的是 RL 程式自己，不是相機或 YOLO。** 只有 RL 時 8 顆就快滿了；站著不推論時只用約 59%，一推論就衝到 685%。相機、影像、網頁、YOLO 全部加起來只要約 1.3 顆。
- 推測原因：推論用的 numpy（OpenBLAS）開了 8 個執行緒，算完 0.4 ms 之後不休息、一直空轉等下一次。確認過小黑用的是 OpenBLAS、沒有設執行緒上限。x86 桌機重現不出來，要在小黑驗證。
- 慢的圈大多卡在推論那段（B 87 圈有 82 圈），符合「執行緒被別的程式擠掉」。
- 小白 12-21（t12）的 `top` 紀錄也有到 762%，兩台都有這個問題。
- P2 這次沒有拔，測試期間三條都沒有斷線。`讀取失敗` 16 次都在 B、C 輪。
- 下一步：REAL_TEST_02，啟動 RL 時限制成 1 個執行緒，重跑 A、B、C。
