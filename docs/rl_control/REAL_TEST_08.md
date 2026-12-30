# 整合測試 08：停下後不再一直重踏＋小白修好後再走一次（小白 192.168.1.58，2026-12-29 寫，約 15 分鐘）

**為什麼：** 07 停下後會「站 0.5 秒、又踏 1 秒」一直重複。走路那邊改好 `deploy_v3.py`，已同步到 `ros2_kid_rl`。這次也順便確認螺絲、刻度修好後走得正不正常。

**模擬（有磁吸間隙，停下後有重踏的次數）：**

| 停之前在做 | 舊 | 新 |
|---|---|---|
| 踏步、前進 0.1、前進 0.3、左移 0.1（共 64 次） | 46 | **1** |
| 轉 0.3、轉 1.0（共 32 次） | 32 | **17** |
| 手往前抬 18°，全部動作（共 48 次） | 46 | **17** |

**轉彎後停下還會偶爾重踏，這是已知的。** 每次「停」模擬都做兩遍，兩遍合起來算一次。

**開始前：**
1. 腿和腰的螺絲都鎖緊，搖一下不會鬆。
2. **歪掉的刻度要裝回原位。** `base` 是照馬達的絕對刻度站的，只改 `stand.ini` 沒有用。
3. 全程掛吊繩（放鬆），一個人在旁邊扶。搖桿 A 隨時停。

---

## 0. 準備

**0-1【實驗室電腦】看會改到哪些檔**（只列出來，不會傳）
```bash
mkdir -p ~/rl_control_logs/robot; rsync -rci -n --exclude __pycache__ ~/ros2_kid_rl/src/rl_control/ iclab@192.168.1.58:ros2_kid_rl/src/rl_control/ 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl08_check.log
```
只應該有五個檔：`deploy_v3_core.py`、`RULES.md`（只填了維護人）、`test/sim_motors.py`、`test/sim_system.py`、`test/test_node.py`（12-30 換電腦改的測試程式，機器人上不會用到）。**有別的檔就先停，貼給 Claude 看。**

**0-2【實驗室電腦】傳過去**
```bash
{ rsync -a --exclude __pycache__ ~/ros2_kid_rl/src/rl_control/ iclab@192.168.1.58:ros2_kid_rl/src/rl_control/ && ssh iclab@192.168.1.58 'mkdir -p ~/rl_test08; md5sum ~/ros2_kid_rl/src/rl_control/rl_control/adapters/deploy_v3_core.py'; } 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl08_push.log
```
要看到 `8f403c094002e4cafb13e878a33f3972`。不用重新編譯。

**0-3 馬達電源關 5 秒再開**（機器人掛著），讓腿的增益回到出廠值。

**0-4【小白 終端 1】CPU 最高速、開主程式**
```bash
sudo jetson_clocks; unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && PYTHONUNBUFFERED=1 ros2 launch usb_cam camera.launch.py 2>&1 | tee ~/rl_test08/launch.log
```
要看到「共連接 23 顆馬達」、「policy_node 就緒」、「腰（9）的增益 P 380、D 500」。

**0-5【小白 終端 2】網頁**
```bash
cd ~/ros2_kid_rl && python3 -m http.server 8000 2>&1 | tee ~/rl_test08/web.log
```
**【實驗室電腦】**
```bash
for p in MotionControlInterface RLWalking; do xdg-open http://192.168.1.58:8000/hurocup_interface/$p.html; sleep 1; done
```

---

## 1. 停下後會不會重踏（RL 頁）

動作頁開全部扭力、stand、放到地上。RL 頁選 `base`、按 ON。

每一項：設好速度，按 Start 走約 5 秒，按空白鍵停，**手不要碰它，看 8 秒**。每項做 2 次，寫下它自己又踏了幾次（0 最好）。

| # | 動作 | 第 1 次 | 第 2 次 |
|---|---|---|---|
| 1 | 站著不動 30 秒（只做 1 次） | | - |
| 2 | 原地踏步（速度全部 0） | | |
| 3 | 前進 0.10（W 兩下） | | |
| 4 | 前進 0.20（W 四下） | | |
| 5 | 後退 0.10（S 兩下） | | |
| 6 | 左移 0.05（A 一下） | | |
| 7 | 右移 0.05（D 一下） | | |
| 8 | 左轉 0.3（Q 三下） | | |
| 9 | 右轉 0.3（E 三下） | | |

## 2. 被推時還會踏

站著，**輕輕**推一下胸口、放手，前後左右各 1 次。旁邊的人準備扶。

| 方向 | 有踏步站穩 | 覺得反應太慢 |
|---|---|---|
| 前、後 | | |
| 左、右 | | |

RL 頁按 OFF，回 stand。

## 3. 測試策略

**【小白 終端 3】**
```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH; export ROS_DOMAIN_ID=58 ROS_LOCALHOST_ONLY=1; source ~/ros2_kid_rl/install/setup.bash && cd ~/rl_test08 && script -q -c "ros2 run strategy rl_test" ~/rl_test08/rl_test.txt
```
每一步按 Enter，最後印「全部完成」。每次停下會印幾秒站穩，07 是 5.5、3.5、0.9 秒。

## 4. 收尾
**4-1** 扶住，動作頁關全部扭力。終端 1、2 按 Ctrl-C，關馬達電源。

**4-2【實驗室電腦】拉回來**（只列出可以刪的，還不會刪）
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.58 t08_shiro 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl08_pull.log
```
**4-3【實驗室電腦】刪掉小白上已經拉回來的**
```bash
python3 ~/isaac_projects/rl_control/tools/pull_robot.py 192.168.1.58 t08_shiro --delete 2>&1 | tee ~/rl_control_logs/robot/kid_58_rl08_delete.log
```
然後說「08 跑完了」。

## 怎樣算過
- 第 2～7 項停下後幾乎不重踏（16 次裡最多 1、2 次）。轉彎後偶爾 1、2 次可以接受。
- 輕推還是會踏步站穩。
- `rl_test` 全部完成。

| 結果 | 下一步 |
|---|---|
| 全過 | 小白驗證完；小黑是 09 |
| 直走停下還是一直重踏 | log 給 Claude，查是哪個條件，再回給走路那邊 |
| 輕推反應太慢或沒踏 | 記下方向，回給走路那邊調門檻 |
| 走起來還是歪或卡 | 先檢查螺絲和刻度，不用急著改程式 |

## 結果
（測完填）
