#!/bin/bash
# 階段 1 模擬測試：run_suite.sh 名稱[:起-迄] …　結果同時存到 logs/mujoco/$SIM_TAG/（沒設就是 <日期>_misc）
cd ~/ros2_kid_rl/src/rl_control || exit 1
export PYTHONDONTWRITEBYTECODE=1
D=~/isaac_projects/rl_control/logs/mujoco/${SIM_TAG:-$(date +%Y%m%d)_misc}; mkdir -p "$D"
f=$D/$(echo "$*" | tr ' :' '__').txt
systemd-run --user --scope -q -p MemoryMax=${SIM_MEM:-4G} -p RuntimeMaxSec=${SIM_SEC:-110} ~/microduck_rl/.venv/bin/python -m rl_control.tools.sim_suite "$@" 2>&1 | grep --line-buffered -v joint_map | tee "$f"
