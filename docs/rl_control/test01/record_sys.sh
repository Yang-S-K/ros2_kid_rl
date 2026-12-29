#!/usr/bin/env bash
# REAL_TEST_01 用：記錄 CPU／GPU 使用率，Ctrl-C 結束。用法：bash ~/rl_test01/record_sys.sh [存檔資料夾]
OUT="${1:-$HOME/rl_test01}/sys"
top -b -d 5 -w 200 > "${OUT}_top.log" 2>&1 &
TOP=$!
trap 'kill $TOP 2>/dev/null' EXIT
tegrastats --interval 1000 2>&1 | while IFS= read -r l; do echo "$(date +%T) $l"; done | tee "${OUT}_tegra.log"
