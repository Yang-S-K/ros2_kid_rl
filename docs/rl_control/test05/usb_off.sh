#!/usr/bin/env bash
# 用軟體斷開一個 USB 裝置幾秒再接回，效果跟拔線一樣，不用拆機器人。只動指定的那一個。
# 用法：sudo bash usb_off.sh imu|P1|P2|P3 [秒數，預設 3]
set -euo pipefail
SYS="${SYS_ROOT:-/sys}"; DEV="${DEV_ROOT:-/dev}"
case "${1:-}" in
    imu) tty=$(ls "$DEV"/ttyACM* 2>/dev/null | head -1 || true) ;;
    P1|P2|P3) tty=$(readlink -f "$DEV/U2D2_$1" || true) ;;
    *) echo "用法：sudo bash usb_off.sh imu|P1|P2|P3 [秒數]"; exit 1 ;;
esac
[ -n "$tty" ] && [ -e "$tty" ] || { echo "❌ 找不到 $1"; exit 1; }
d=$(readlink -f "$SYS/class/tty/$(basename "$tty")/device")
while [ "$d" != "/" ] && [ ! -f "$d/idVendor" ]; do d=$(dirname "$d"); done
[ -f "$d/idVendor" ] || { echo "❌ 找不到 $tty 的 USB 裝置"; exit 1; }
if [ "$(cat "$d/bDeviceClass" 2>/dev/null)" = "09" ]; then echo "❌ $d 是 hub，不動"; exit 1; fi
id=$(basename "$d"); drv="$SYS/bus/usb/drivers/usb"
[ -w "$drv/unbind" ] || { echo "❌ 要用 sudo"; exit 1; }
back() { echo "$id" > "$drv/bind" 2>/dev/null || true; }
trap back EXIT                       # 中途按 Ctrl-C 也會接回去
echo "$(date +%T.%N | cut -c1-12) 斷開 $1（$tty，USB $id）"
echo "$id" > "$drv/unbind"
sleep "${2:-3}"
back; trap - EXIT
sleep 2
echo "$(date +%T.%N | cut -c1-12) 接回來了：$(ls "$DEV"/ttyACM* "$DEV"/U2D2_* 2>/dev/null | xargs -n1 basename | tr '\n' ' ')"
