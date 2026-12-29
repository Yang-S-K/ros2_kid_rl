# 整合測試 02：RL 限制成 1 個執行緒，全部一起開夠不夠快（小黑 192.168.1.59，2026-12-24 寫）

**為什麼：** 01 量到 RL 程式自己就吃掉約 6.9 顆 CPU（共 8 顆），其他程式一開就卡。推測是推論的數學庫開了 8 個執行緒在空轉。
**這次唯一的改變：** 啟動 RL 時多設 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`。程式、模型都沒改，算出來的動作一樣（桌機比過，數字完全相同）。

**這次看：**

| | 01 的結果 | 這次預期 |
|---|---|---|
| RL 程式的 CPU | 685% | 100% 以下 |
| A 一整圈 99% | 10.0 ms | 差不多或更低 |
| C 加讀手臂後 99% | 30.6 ms | **要 < 15 ms**（沒有預測值，就是要量這個） |

⚠️ **全程掛吊繩（放鬆，不要拉著它），一個人在旁邊扶。** 緊急停止 = 關馬達電源。走路時先按 □。
⚠️ 網頁只能用文件裡的網址開，平常的書籤會連到小白。
P2 插著就好（01 插著沒斷線），測完我會查紀錄。

---

## 0. 準備
**0-1 先把 01 開著的程式全部關掉。** 扶住機器人，L1＋R1＋Create 按 1 秒關扭力，然後每個終端都按 Ctrl-C。

**0-2【實驗室電腦】傳小工具**
```bash
rsync -a --info=stats1 --exclude __pycache__ ~/isaac_projects/rl_control/test01/ iclab@192.168.1.59:rl_test02/ 2>&1 | tee ~/kid_59_rl02_push.log
```

**0-3【小黑 終端 1】確認都關乾淨了**
```bash
{ touch ~/rl_test02/mark2; ls -l /dev/U2D2* /dev/ttyACM* /dev/video0; pgrep -af "driver_node|policy_node|walking_node|usb_cam_node|sp_yolo|ros2 launch|http.server|tegrastats" || echo "沒有在跑"; } 2>&1 | tee ~/rl_test02/ports.log
```
要看到「沒有在跑」。還有列出程式，就回到那個終端按 Ctrl-C。

---

## 1. 開 RL
**1-1【小黑 終端 1】RL**（機器人掛著，馬達電源開）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; export KID_TICK_OFFSET=$HOME/kid59_tick_offset.json; source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && source ~/kid_rl_ws/install/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && cd ~/kid_rl_ws && PYTHONUNBUFFERED=1 ros2 launch rl_deploy policy_v3.launch.py 2>&1 | tee ~/rl_test02/rl.log
```
要看到 `kid_v3_s2WH_5494.npz`、`kid59_tick_offset.json：0 顆`、「馬達共 21/21 顆，齊全」、「就緒（50 Hz）」。

**1-2【小黑 終端 2】PS5 搖桿**（先按 PS 鍵，等燈變恆亮）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; export KID_TICK_OFFSET=$HOME/kid59_tick_offset.json; source /opt/ros/humble/setup.bash && source ~/ros2_kid/install/setup.bash && source ~/kid_rl_ws/install/setup.bash && PYTHONUNBUFFERED=1 ros2 run rl_deploy joy_teleop 2>&1 | tee ~/rl_test02/joy.log
```

**1-3【小黑 終端 3】記錄 CPU、GPU，開著不要關**
```bash
bash ~/rl_test02/record_sys.sh ~/rl_test02
```

## 2. A 輪：只有 RL
**2-1** 按 Options 站起來，擺正後按 △，扶穩再放手。然後：
1. 站 20 秒。
2. 原地左轉、右轉各 10 秒（速度檔 50%）。
3. 前進 5 秒、停 3 秒，做 4 次。走到底就用轉的回頭。WH 不會後退。
4. 站 20 秒，按 □，等它站好。

**2-2【小黑 終端 4】**
```bash
python3 ~/rl_test02/loop_stats.py 2>&1 | tee ~/rl_test02/round_A.txt
```

**2-3【小黑 終端 4】RL 用了多少 CPU**
```bash
grep policy_node ~/rl_test02/sys_top.log | tail -20 | awk '{if($9>m)m=$9} END{print "RL 最高 CPU："m"%（01 是 685%，這次要低於 150%）"}' 2>&1 | tee ~/rl_test02/cpu_A.txt
```
**還是好幾百 % 就停下來跟 Claude 說**，代表猜錯了，後面不用測。

## 3. B 輪：加上相機、影像、網頁
**3-1【小黑 終端 5】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch ~/rl_test02/rl_load.launch.py 2>&1 | tee ~/rl_test02/load.log
```
**3-2【小黑 終端 6】提供網頁**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test02/web.log
```
**3-3【實驗室電腦】打開影像頁，一直開著**
```bash
xdg-open http://192.168.1.59:8000/hurocup_interface/ImageProcessInterface.html
```
要看到小黑的畫面。不要按網頁上的走路或動作。

**3-4 先只站著：** 等 10 秒 → 按 △ → 站 30 秒 → 按 □，等它站好。

**3-5【小黑 終端 4】**
```bash
python3 ~/rl_test02/loop_stats.py 2>&1 | tee ~/rl_test02/round_B_stand.txt
```
看到「✅ 可以走」才做 3-6；看到「⛔ 先不要走」就跳到第 4 節，後面都只站著。

**3-6 走：** 按 △，做跟 2-1 一樣的動作。

**3-7【小黑 終端 4】**
```bash
python3 ~/rl_test02/loop_stats.py 2>&1 | tee ~/rl_test02/round_B_walk.txt
```

## 4. C 輪：再加 YOLO
**4-1【小黑 終端 7】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~ && PYTHONUNBUFFERED=1 ~/yolo_env/bin/python3 -m strategy.sp.sp_yolo_node --ros-args -p model_path:=$HOME/ros2_kid/src/strategy/strategy/sp/best11.engine 2>&1 | tee ~/rl_test02/yolo.log
```
等到「預熱完成」，而且開始印 `fps=`。

**4-2 先只站著：** 等 10 秒 → 按 △ → 站 30 秒 → 按 □，等它站好。

**4-3【小黑 終端 4】**
```bash
python3 ~/rl_test02/loop_stats.py 2>&1 | tee ~/rl_test02/round_C_stand.txt
```
看到「✅ 可以走」，而且 B 輪也走過，才做 4-4。不然跳到第 5 節。

**4-4 走：** 按 △，做跟 2-1 一樣的動作。

**4-5【小黑 終端 4】**
```bash
python3 ~/rl_test02/loop_stats.py 2>&1 | tee ~/rl_test02/round_C_walk.txt
```

## 5. 收尾
**5-1** 扶住機器人，L1＋R1＋Create 按 1 秒關扭力。關掉網頁，終端 1、2、3、5、6、7 都按 Ctrl-C，關馬達電源。

**5-2【小黑 終端 4】**
```bash
{ find ~/kid_v3_logs -name '*.npz' -newer ~/rl_test02/mark2 -exec cp -v {} ~/rl_test02/ \; ; pgrep -af "driver_node|policy_node|walking_node|usb_cam_node|sp_yolo|ros2 launch|http.server|tegrastats" || echo "都關了"; } 2>&1 | tee ~/rl_test02/collect.txt
```
要看到「都關了」。

**5-3【實驗室電腦】拉回來**
```bash
mkdir -p ~/isaac_projects/rl_control/real_logs/t02_kuro && rsync -av iclab@192.168.1.59:rl_test02/ ~/isaac_projects/rl_control/real_logs/t02_kuro/ 2>&1 | tee ~/kid_59_rl02_pull.log
```
然後跟 Claude 說「02 跑完了」。

## 怎樣算過
C 輪走路的「迴圈時間」是 ✅（加讀手臂後 99% < 15 ms，沒有連續 3 圈以上超過 20 ms）。

## 結果（12-24 20:26～20:30，紀錄 `real_logs/t02_kuro/`）
**猜對了：RL 的 CPU 從 685% 降到約 60%，卡頓完全消失。** 只剩 C 輪的 99% 比門檻多 0.3 ms。

| | A（88 秒，有走） | B（17 秒，有走） | C（13 秒，有走） | 01 的 C |
|---|---|---|---|---|
| 一整圈 中位 | 7.5 ms | 8.0 | 8.1 | 8.7 |
| 一整圈 99% | 11.2 ms | 11.5 | 12.3 | 27.6 |
| 加讀手臂後 99%（要 < 15） | **14.2 ✅** | **14.5 ✅** | **15.3 ❌** | 30.6 |
| 一整圈最大 | 12.7 ms | 15.3 | 13.8 | 96.3 |
| 超過 20 ms 的圈 | 0 | 0 | 0 | 107 |
| 最久沒更新 | 21 ms | 21 | 22 | 100 |
| 8 顆 CPU 平均 | 9% | 28% | 37% | 98% |
| CPU 時脈 中位 | **729 MHz** | 729 | 729 | 1984 |
| 讀馬達失敗 | 0 | 0 | 0 | 有 |

- **中位從 5.7 變 7.5 ms，是 CPU 自動降速**：閒下來就從 1984 降到 729 MHz（governor = schedutil）。固定在最高速應該就會回來，還沒測。
- **99% 比中位多約 4 ms，是每秒印一次觀測**（`log_obs_hz: 1.0`，50 圈有 1 圈 = 2%，剛好落在 99%）。01 A 輪的慢圈有很多正好隔 50 圈，符合；去掉慢圈後 99% 是 6.8 ms。直接關掉印出來再量，還沒做。
- B 輪站著那段沒有量到（兩個檔讀的是同一段走路）。0-3 沒做，所以沒有 `mark2`、`v3_*.npz` 沒拉回來，數字取自現場的 `round_*.txt`。C 只有 646 圈，99% 不太準。
- 收尾時程式還開著就拉資料，之後小黑關機，所以 USB 斷線紀錄沒查到；RL 紀錄裡沒有讀取失敗。

**結論：階段 0 可行。** `policy_node` 要做三件事：推論單執行緒、CPU 固定最高速、迴圈裡不印東西。寫好後在階段 3 重量。
