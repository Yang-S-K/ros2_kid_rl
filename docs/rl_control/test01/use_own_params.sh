#!/usr/bin/env bash
# REAL_TEST_01 用：複本是從小白來的，站姿和動作不能直接用在別台。
# 把「這台自己的」~/ros2_kid 裡每個 Parameter 資料夾，和 IMU 程式 switch.py（小黑的 pitch／roll 正負號跟小白相反），
# 換進複本 ~/ros2_kid_rl。原本那包只讀、不改。
# 用法：bash ~/rl_test01/use_own_params.sh
set -euo pipefail
SRC="${1:-$HOME/ros2_kid}/src/strategy/strategy"
DST="${2:-$HOME/ros2_kid_rl}/src/strategy/strategy"
[ -f "$SRC/Parameter/stand.ini" ] || { echo "❌ 找不到 $SRC/Parameter/stand.ini"; exit 1; }
[ -d "$DST/Parameter" ] || { echo "❌ 找不到 $DST"; exit 1; }
case "$DST" in *ros2_kid_rl*) ;; *) echo "❌ 目的地不是複本：$DST"; exit 1;; esac
cd "$SRC"
while IFS= read -r d; do
    mkdir -p "$DST/$d"
    rsync -a --delete --exclude /policy "$SRC/$d/" "$DST/$d/"     # policy/ 是複本才有的，不能刪
    echo "換好 $d"
done < <(find . -maxdepth 2 -type d -name Parameter | sort)
cp -p strategy.ini strategy.js "$DST/"
SW=motionpackage/motionpackage/switch.py
cp -p "$SRC/../../$SW" "$DST/../../$SW"
grep -n "'yaw', 'pitch', 'roll'" "$DST/../../$SW"
diff -r -x policy "$SRC/Parameter" "$DST/Parameter" && cmp "$SRC/strategy.ini" "$DST/strategy.ini" && cmp "$SRC/../../$SW" "$DST/../../$SW" && echo "✅ 複本現在用這台自己的站姿、動作和 IMU 程式"
