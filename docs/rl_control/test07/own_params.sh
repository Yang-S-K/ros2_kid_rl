#!/usr/bin/env bash
# REAL_TEST_07（小白）用：把「這台自己的」~/ros2_kid 裡每個 Parameter 資料夾（站姿、動作、HSV、相機）和目前選的項目，放進複本 ~/ros2_kid_rl，
# 再建立這台自己的 ~/kid_robot.ini（IMU 正負號，小白 1）。原本那包只讀、不改。
# 用法：bash ~/rl_test07/own_params.sh
set -euo pipefail
R="${1:-$HOME}"; SRC="$R/ros2_kid/src/strategy/strategy"; DST="$R/ros2_kid_rl/src/strategy/strategy"; INI="$R/kid_robot.ini"
[ -f "$SRC/Parameter/stand.ini" ] || { echo "❌ 找不到 $SRC/Parameter/stand.ini"; exit 1; }
[ -d "$DST/Parameter/policy/base" ] || { echo "❌ 找不到 $DST/Parameter/policy/base，先傳檔"; exit 1; }
cd "$SRC"
while IFS= read -r d; do
    mkdir -p "$DST/$d"
    rsync -a --delete --exclude /policy "$SRC/$d/" "$DST/$d/"     # policy/ 是複本才有的，不能刪
done < <(find . -maxdepth 2 -type d -name Parameter | sort)
cp -p strategy.ini strategy.js "$DST/"
[ -e "$INI" ] || printf '[imu]\npitch_roll_sign = 1        ; 小白 1、小黑 -1\n' > "$INI"
echo "原本的 switch.py："; grep -n "'yaw', 'pitch', 'roll'" "$R/ros2_kid/src/motionpackage/motionpackage/switch.py" || true
echo "$INI："; cat "$INI"
diff -r -x policy "$SRC/Parameter" "$DST/Parameter" && cmp "$SRC/strategy.ini" "$DST/strategy.ini" && echo "✅ 複本現在用這台自己的站姿和動作"
