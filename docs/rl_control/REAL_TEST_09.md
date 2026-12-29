# 整合測試 09：小黑更新到最新這包（小黑 192.168.1.59，2026-12-29 寫，約 35 分鐘）

**為什麼：** 小黑 06 測的是舊版。這次更新後要確認平常功能、停下後不再重踏，兩台就用同一包。

**小黑還沒測過的：**
- IMU 正負號改讀 `~/kid_robot.ini`（小黑是 -1）
- 腰 9 號增益固定 P 380、D 500
- 新的 RL 網頁和鍵盤
- 手停在原地（`exit_hold`）
- 停下後不再一直重踏（`deploy_v3_core.py`）

**重踏已經有好消息：** 12-29 走路那邊在小黑用同樣的新規則走，直走停下 7 次都沒有自己踏（每次只看 2～3 秒）。這次在整套系統裡看久一點。

**開始前：**
1. 小黑借出去過，先確認沒有別人在用，也沒有別的程式在跑。
2. 腿和腰的螺絲搖一下，鬆的先鎖。12-29 走路比前一天晃，還不確定原因。
3. 全程掛吊繩（放鬆），一個人在旁邊扶。搖桿 × 隨時停。

---

## 0. 準備

**0-1【實驗室電腦】看 06 之後有沒有人改過小黑的這包**（只看）
```bash
mkdir -p ~/rl_control_logs/robot; ssh iclab@192.168.1.59 'cat ~/kid_robot.ini 2>/dev/null || echo "還沒有 kid_robot.ini"; pgrep -af "[d]river_node|[p]olicy_node|[j]oy_teleop|[w]alking_node" || echo "沒有在跑"; echo "改過的檔："; find ~/ros2_kid_rl \( -name build -o -name install -o -name log -o -name __pycache__ -o -name .git \) -prune -o -type f -newermt "2026-12-28 10:45" -print; echo "列完了"' 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl09_check.log
```
要看到「沒有在跑」，「改過的檔」下面是空的。**有列出檔案就先停，貼給 Claude 看**，直接傳會蓋掉。

**0-2【實驗室電腦】建 IMU 設定、傳過去**
```bash
{ ssh iclab@192.168.1.59 '[ -e ~/kid_robot.ini ] || printf "[imu]\npitch_roll_sign = -1\n" > ~/kid_robot.ini; cat ~/kid_robot.ini' && rsync -a --info=stats1 --exclude .git --exclude __pycache__ --exclude /build --exclude /install --exclude /log --exclude /venv --exclude /snap --exclude '*.whl' --exclude /src/usb_cam/config ~/ros2_kid_rl/ iclab@192.168.1.59:ros2_kid_rl/ && rsync -a --exclude __pycache__ ~/isaac_projects/rl_control/test07/ iclab@192.168.1.59:rl_test09/ && echo "傳好了"; } 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl09_push.log
```
要看到 **`pitch_roll_sign = -1`** 和「傳好了」。是 1 就停。

**0-3【小黑 終端 1】換回小黑自己的站姿和動作，編譯、檢查**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash && cd ~/ros2_kid_rl && { bash ~/rl_test09/own_params.sh && colcon build --symlink-install && source install/setup.bash && ros2 run rl_control check_policy base t_test t_full t_hold; cat ~/kid_robot.ini; md5sum src/rl_control/rl_control/adapters/deploy_v3_core.py; ls /dev/video0 /dev/ttyACM* /dev/U2D2_*; } 2>&1 | tee ~/rl_test09/build.log
```
要看到：
- 「複本現在用這台自己的站姿和動作」、`packages finished`，沒有 `failed`
- 四個 policy 都載入。`base` 跟 stand 只差約 0.4°（12-29 改過 stand，以前是約 22°）
- `pitch_roll_sign = -1`、`8f403c094002e4cafb13e878a33f3972`
- `/dev/video0`、`/dev/ttyACM0`、三個 `U2D2`

**0-4 馬達電源關 5 秒再開**（機器人掛著），讓腿的增益回到出廠值。

**0-5【小黑 終端 1】CPU 最高速、開主程式**
```bash
sudo jetson_clocks; unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test09/launch.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」、「腰（9）的增益 P 380、D 500」，而且**沒有**「沒有 …kid_robot.ini」。

**0-6【小黑 終端 2】網頁**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test09/web.log
```
**【實驗室電腦】**
```bash
for p in MotionControlInterface WalkingInterface ImageProcessInterface RLWalking; do xdg-open http://192.168.1.59:8000/hurocup_interface/$p.html; sleep 1; done
```

---

## 1. 平常的功能（policy 不開）

| # | 做什麼 | 要看到 | 正常？ |
|---|---|---|---|
| 1 | 影像頁 | 有畫面 | |
| 2 | 動作頁開全部扭力 → stand → 放到地上 | 跟平常一樣站好 | |
| 3 | 走路頁按 IMU reset，扶著**往前傾**，再**往右傾** | Pitch、Roll 的正負跟平常一樣 | |
| 4 | 做一個腰會轉的動作，再回 stand | 腰轉得到位 | |
| 5 | 走路頁原地踏步幾秒，停 | 跟平常一樣 | |

**第 3 項不對就停，不要開 policy。**

## 2. 停下後會不會重踏（RL 頁）

選 `base`、按 ON，約 4 秒站好。先點一下頁面空白處，鍵盤才有作用。

每一項：設好速度，按 Start 走約 5 秒，按空白鍵停，**手不要碰它，看 8 秒**。每項做 2 次，寫下它自己又踏了幾次。換下一項前按 R 歸零。

| # | 動作 | 第 1 次 | 第 2 次 |
|---|---|---|---|
| 1 | 站著不動 30 秒（只做 1 次）。**看腰和肩膀會不會自己晃** | | - |
| 2 | 原地踏步（速度全部 0） | | |
| 3 | 前進 0.10（W 兩下） | | |
| 4 | 前進 0.20（W 四下） | | |
| 5 | 後退 0.10（S 兩下） | | |
| 6 | 左移 0.05（A 一下） | | |
| 7 | 右移 0.05（D 一下） | | |
| 8 | 左轉 0.3（Q 三下） | | |
| 9 | 右轉 0.3（E 三下） | | |

左右移幾乎不動、還會慢慢往後退，是這顆模型本來就會的。

**搖桿：** 按 △ 拿控制權，往前推走著按 ×，要停下。按 □ 回 stand。正常？＿＿＿

## 3. 手停在原地

**【小黑 終端 3】**（站在 stand、policy 關著，每一步按 Enter）
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test09 && script -q -c "ros2 run strategy rl_test hold" ~/rl_test09/hold.txt
```
換成 `base` 和關 policy 時，手都要停在前面不動；最後 stand 才慢慢放下。正常？＿＿＿

## 4. 測試策略

**【小黑 終端 3】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test09 && script -q -c "ros2 run strategy rl_test" ~/rl_test09/rl_test.txt
```
每一步按 Enter，最後印「全部完成」。正常？＿＿＿

## 5. 收尾

**5-1** 扶住，動作頁關全部扭力。終端 1、2 按 Ctrl-C，關馬達電源。

**5-2【實驗室電腦】拉回來**（只列出可以刪的，還不會刪）
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t09_kuro 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl09_pull.log
```
**5-3【實驗室電腦】刪掉小黑上已經拉回來的**
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.59 t09_kuro --delete 2>&1 | tee ~/rl_control_logs/robot/kid_59_rl09_delete.log
```
然後說「09 跑完了」，不正常的一起說。

## 怎樣算過
- 第 1 節都跟平常一樣，IMU 正負號對。
- 第 2 節第 2～7 項幾乎不重踏（12 次裡最多 1 次）。轉彎後偶爾 1、2 次可以接受。
- `rl_test` 兩種都印「全部完成」。

| 結果 | 下一步 |
|---|---|
| 全過 | 小黑也是最新版，剩小白鎖好後跑 08 |
| IMU 正負號反了 | 停，把 `launch.log` 和 `~/kid_robot.ini` 給 Claude |
| 直走停下還是一直重踏 | log 給 Claude，查是哪個條件 |
| 肩膀還是晃 | 記下 policy 開著還是關著。走路那邊也看到了，打算調肩膀的增益，不擋這次 |

## 結果（12-29 小黑，20:42～20:49）→ 過
使用者：都跑完了，沒有回報不正常。log 在 `real_logs/t09_kuro/`，小黑上的已刪。

| 項目 | log 看到的 |
|---|---|
| 更新 | 8 個套件編譯過、四個 policy 載入、`base` 跟 stand 差 0.4°、`kid_robot.ini` 是 -1、腰增益 380／500 有寫入 |
| 停下後重踏 | 走完停下 9 次，**0 次重踏**；其中站住超過 9 秒的 4 次（後退、旋轉 0.7、前進 0.20、左轉 0.3 之後） |
| 同一段紀錄重算規則 | 站住超過 0.5 秒的 7 次：舊規則會觸發 3 次（0.50～0.54 秒），新規則 0 次（`tools/restep_replay.py`） |
| `rl_test` | 全部完成，站穩 1.0、1.6、1.2 秒（小白 07 是 5.5、3.5、0.9） |
| `rl_test hold` | 全部完成；換 `base` 後 1、5 號刻度變化 ≤ 1 |
| 傾角 | 最大 5.2° |
| 站著的左右晃 | yaw 角速度 sd 最大 0.04 rad/s（不含 `rl_test` 動手那段的 0.07），門檻 0.08 |
| 迴圈 | POLICY 99% 13.0 ms（門檻 15），超過 20 ms 3 圈、都是單獨一圈 |

**沒照文件做滿、或 log 看不出來的：**
- 網頁那段是邊走邊換方向，真正停下只有 2 次，不是每個方向各停 2 次。前進 0.10、踏步後的停下是 `rl_test` 那幾次，只看了約 2 秒；左右移之後沒有停過。
- 有動過搖桿：放開會停，沒看到按 ×（06 測過）。
- IMU 正負號、腰轉到不到位、肩膀晃不晃，log 看不出來，以使用者看到的為準。
- 使用者在動作頁存過 `mar` 的 1 號動作，只在 `ros2_kid_rl` 這份；下次跑 `own_params.sh` 會換回 `~/ros2_kid` 的。
