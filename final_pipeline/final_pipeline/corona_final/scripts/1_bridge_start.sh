#!/bin/bash
source "$(dirname "$0")/env.sh"; source /opt/ros/humble/setup.bash
for p in $(pids localization/shapecam_ros_bridge.py); do kill -TERM $p; done; sleep 1
cd $D && setsid nohup python3 -u $ELQ/localization/shapecam_ros_bridge.py --map $MAP $( [ "$YAW" = cam ] || echo --yaw-const 0 ) "$@" --log run_logs/shapecam_$(date +%m%d_%H%M).jsonl > run_logs/bridge.txt 2>&1 < /dev/null &
sleep 5; tail -1 $D/run_logs/bridge.txt | cut -c1-220
