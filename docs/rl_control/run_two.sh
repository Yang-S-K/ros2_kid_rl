#!/bin/bash
# 兩批同時跑，每批 3 個行程、記憶體上限 2 GB：run_two.sh "第一批" "第二批"
export SIM_PROCS=3 SIM_MEM=2G SIM_TAG=${SIM_TAG:-$(date +%Y%m%d)_misc}
for a in "$1" "$2"; do ~/isaac_projects/rl_control/run_suite.sh $a >/dev/null & done; wait
for a in "$1" "$2"; do cat ~/isaac_projects/rl_control/logs/mujoco/$SIM_TAG/$(echo "$a" | tr ' :' '__').txt; done
