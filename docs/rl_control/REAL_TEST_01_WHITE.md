# 整合測試 01（小白版，先不用；目前改用小黑，見 REAL_TEST_01.md）：複本能不能用、全部一起開時 RL 迴圈夠不夠快（小白 192.168.1.58，2026-12-24 寫）

**為什麼：** 之後要把 RL 走路併進 `camera.launch.py`。寫程式前先確認兩件事：
1. 複本 `~/ros2_kid_rl` 跟平常的系統一樣能用，而且存檔不會寫到原本的 `~/ros2_kid`。
2. 相機、影像、網頁、YOLO 都開著時，RL 每圈來不來得及跑完（每圈額度 20 ms）。

**這次第一次上機的東西：** 複本 `ros2_kid_rl`、`rl_load.launch.py`（只開不碰馬達的節點）。
**沒有新的：** 模型用 WB2 和原本的站姿，`kid_rl_ws` 不更新。

⚠️ **全程掛吊繩（放鬆，不要拉著它），一個人在旁邊扶。** 電池充飽。
⚠️ **緊急停止 = 關馬達電源。** RL 走路時先按 X；LB＋RB＋View 按 1 秒會關扭力，要先扶住。
⚠️ 第 1 節和第 2 節**不能同時開**，會搶馬達。`~/ros2_kid` 的主程式也要先關掉。

每個指令上面都寫了在哪台打。照順序貼，不用改內容。

---

## 0. 準備

**0-1【實驗室電腦】先看小白上的狀況**（只看，不會改）
```bash
ssh iclab@192.168.1.58 'ls -d ~/ros2_kid_rl ~/rl_test01; df -h ~ | tail -1; cd ~/ros2_kid && git log -1 --oneline && git status --short; ls ~/kid_rl_ws/src/rl_deploy/models | grep -i wb2' 2>&1 | tee ~/kid_58_rl01_check.log
```
要看到：
- `ros2_kid_rl` 和 `rl_test01` 都是 `No such file or directory`。**如果已經有了，停下來問 Claude。**
- 空間（`Avail`）至少 3G。
- `3917778`。不是這個、或下面列出別的檔案，代表小白又改過，跟 Claude 說，測試可以繼續。
- `kid_v3_s1WB2_7400.npz` 和 `kid_v3_ref_gait_wb2.npz`。

**0-2【實驗室電腦】把複本和小工具傳過去**
```bash
{ rsync -a --info=stats1 --exclude .git --exclude __pycache__ --exclude venv --exclude snap --exclude '*.whl' ~/ros2_kid_rl/ iclab@192.168.1.58:ros2_kid_rl/ && rsync -a --info=stats1 --exclude __pycache__ ~/isaac_projects/rl_control/test01/ iclab@192.168.1.58:rl_test01/; } 2>&1 | tee ~/kid_58_rl01_push.log
```

**0-3【實驗室電腦】確認傳過去的內容一樣**
```bash
{ rsync -rcni --exclude .git --exclude __pycache__ --exclude venv --exclude snap --exclude '*.whl' ~/ros2_kid_rl/ iclab@192.168.1.58:ros2_kid_rl/ && rsync -rcni --exclude __pycache__ ~/isaac_projects/rl_control/test01/ iclab@192.168.1.58:rl_test01/ && echo "比對完成"; } 2>&1 | tee ~/kid_58_rl01_verify.log
```
只看到「比對完成」就對了。上面有列出檔名 = 那個檔案不一樣，停下來問 Claude。

**0-4【小白】編譯複本**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && colcon build --symlink-install 2>&1 | tee ~/rl_test01/build.log
```
最後要看到 `7 packages finished`，沒有 `failed`。`stderr output` 的警告不用管。

---

## 1. 複本跟平常一樣能用嗎

**1-1【小白 終端 1】做時間記號，然後開複本的主程式**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source ~/ros2_kid_rl/install/setup.bash && touch ~/rl_test01/mark1 && sleep 1 && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test01/part1_launch.log
```

**1-2【實驗室電腦】開複本的網頁**
```bash
xdg-open ~/ros2_kid_rl/hurocup_interface/index.html
```
⚠️ **一定要用這個指令開。** 平常的書籤開到的是原本那包。確認網址裡是 `ros2_kid_rl`，IP 選 `192.168.1.58`。

**1-3 功能：跟平常一樣就打勾**

| 做什麼 | 正常？ |
|---|---|
| 影像頁有畫面 | |
| 動作頁開扭力、按 stand，站好 | |
| 執行一個平常用的動作 | |
| 轉頭 | |
| 走路頁：原地踏步幾秒，停 | |

**1-4 存檔：四個都做，數值都不要改**

| 頁面 | 按什麼 | 完成 |
|---|---|---|
| 走路頁 | Send Gait（送出後會自動存檔，腳可能會動一下） | |
| 影像頁 | 色模的 Save | |
| 影像頁 | Camera Save | |
| 動作頁 | ReadStand → 取消勾選 Locked Stand → SaveStand → Yes | |

**1-5【小白 終端 2】看存檔寫到哪裡**
```bash
{ echo "=== 原本那包（下面要是空的）"; find ~/ros2_kid -newer ~/rl_test01/mark1 -type f -not -path '*/.git/*' -not -path '*/__pycache__/*'; echo "=== 複本（要有剛才存的檔）"; find ~/ros2_kid_rl/src -newer ~/rl_test01/mark1 -type f -not -path '*/__pycache__/*'; echo "=== 結束"; } 2>&1 | tee ~/rl_test01/part1_saved.txt
```
- **「原本那包」下面一定要是空的。** 有列出檔案就停下來，把結果給 Claude。
- 「複本」要有 `WalkingParameter.ini`、`hsv.ini`、`CameraSet.ini`、`stand.ini`、`29.ini`。

**1-6** 扶住機器人，網頁關扭力，終端 1 按 Ctrl-C，等它完全結束。

---

## 2. 全部一起開，RL 夠不夠快

一共三輪，RL 從頭到尾不用重開，每輪多加一些程式：

| 輪 | 開著什麼 |
|---|---|
| A | 只有 RL（對照） |
| B | ＋相機、影像、網頁、傳統走路節點 |
| C | ＋YOLO |

**2-1【小白 終端 1】RL**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source ~/kid_rl_ws/install/setup.bash && cd ~/kid_rl_ws && PYTHONUNBUFFERED=1 ros2 launch rl_deploy policy_v3.launch.py model:=kid_v3_s1WB2_7400.npz ref_gait:=kid_v3_ref_gait_wb2.npz quiet_stand:=true push_early:=true 2>&1 | tee ~/rl_test01/part2_rl.log
```
要看到「模型 kid_v3_s1WB2_7400.npz」和「就緒（50 Hz）」。

**2-2【小白 終端 2】搖桿**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source ~/kid_rl_ws/install/setup.bash && PYTHONUNBUFFERED=1 ros2 run rl_deploy joy_teleop --ros-args -p vx_back:=0.3 -p wz_inp:=1.1 2>&1 | tee ~/rl_test01/part2_joy.log
```

**2-3【小白 終端 3】記錄 CPU、GPU，開著不要關**
```bash
bash ~/rl_test01/record_sys.sh
```

### A 輪：只有 RL
**2-4** Menu → Y，手離開。站 20 秒 → 原地左右轉各 10 秒 → 速度檔 50% 前進、後退共 30 秒 → 站 20 秒 → 按 X，等它站好。

**2-5【小白 終端 4】看結果**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_A.txt
```

### B 輪：加上相機、影像、網頁
機器人照樣站著（扭力開著），不用重按 Menu。

**2-6【小白 終端 5】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch ~/rl_test01/rl_load.launch.py 2>&1 | tee ~/rl_test01/part2_load.log
```

**2-7【實驗室電腦】打開影像頁，一直開著**（有人在看畫面才會真的有負擔）
```bash
xdg-open ~/ros2_kid_rl/hurocup_interface/ImageProcessInterface.html
```
要看到畫面。**這一節不要按網頁上的走路或動作。**

**2-8 先只站著：** 等 10 秒 → 按 Y → 站 30 秒 → 按 X，等它站好。

**2-9【小白 終端 4】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_B_stand.txt
```
**看到「✅ 可以走」才做 2-10。** 看到「⛔ 先不要走」就跳到 2-12，C 輪也只站著。

**2-10 走：** 按 Y，做跟 2-4 一樣的動作，按 X。

**2-11【小白 終端 4】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_B_walk.txt
```

### C 輪：再加 YOLO
**2-12【小白 終端 6】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 run strategy sp_yolo 2>&1 | tee ~/rl_test01/part2_yolo.log
```
等到「預熱完成」，而且沒有一直印「等待影像」。

**2-13 先只站著：** 等 10 秒 → 按 Y → 站 30 秒 → 按 X，等它站好。

**2-14【小白 終端 4】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_C_stand.txt
```
**看到「✅ 可以走」，而且 B 輪也走過，才做 2-15。** 不然跳到第 3 節。

**2-15 走：** 按 Y，做跟 2-4 一樣的動作，按 X。

**2-16【小白 終端 4】**
```bash
python3 ~/rl_test01/loop_stats.py 2>&1 | tee ~/rl_test01/round_C_walk.txt
```

---

## 3. 收尾
**3-1** 扶住機器人，LB＋RB＋View 按 1 秒關扭力。終端 1、2、3、5、6 都按 Ctrl-C，關馬達電源。

**3-2【小白 終端 4】把這次的 RL 紀錄放在一起**
```bash
find ~/kid_v3_logs -name '*.npz' -newer ~/rl_test01/mark1 -exec cp -v {} ~/rl_test01/ \; 2>&1 | tee ~/rl_test01/collect.txt
```

**3-3【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t01 && rsync -av iclab@192.168.1.58:rl_test01/ ~/isaac_projects/rl_control/real_logs/t01/ 2>&1 | tee ~/kid_58_rl01_pull.log
```
然後跟 Claude 說「01 跑完了」。

## 怎樣算過
**第 1 節：** 功能都正常，而且原本那包沒有任何檔案被改。

**第 2 節：** C 輪走路的「迴圈時間」是 ✅，也就是：
- 99% 的圈加上讀手臂的 3 ms 之後 < 15 ms。現在的 RL 走路時不讀手臂，之後的 `policy_node` 每圈都要讀，所以先加上去。
- 沒有連續 3 圈以上超過 20 ms。

| | 對照（12-24 REAL_TEST_27，只開 RL） | A | B 站 | B 走 | C 站 | C 走 |
|---|---|---|---|---|---|---|
| 一整圈 中位 | 5.5、5.8 ms | | | | | |
| 一整圈 99% | 10.3、11.2 ms | | | | | |
| 加讀手臂後 99%（要 < 15） | 13.3、14.2 ms | | | | | |
| 超過 20 ms 最長連續（要 ≤ 2） | 1、2 圈 | | | | | |
| 最久沒更新 | 35、45 ms | | | | | |

B、C 沒有預測值，以前沒量過，這次就是要量這個。只開 RL 離 15 ms 也只剩 1～2 ms，**所以 B、C 沒過也不意外**，看哪一輪開始變差就知道是誰在搶：

| 結果 | 代表 |
|---|---|
| A 就沒過 | 小白有背景程式在搶 CPU，先找出來，B、C 先不用看 |
| A 過、B 沒過 | 相機、影像或網頁在搶 |
| B 過、C 沒過 | YOLO 在搶 |
| 全過 | 可以開始寫 `policy_node` |

## 結果
（測完填）
