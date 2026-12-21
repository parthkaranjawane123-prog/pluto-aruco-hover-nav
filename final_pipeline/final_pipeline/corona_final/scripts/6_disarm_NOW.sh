#!/bin/bash
source "$(dirname "$0")/env.sh"
P=(); for n in $DRONES; do timeout 3 ros2 topic pub --times 3 /drone$n/elq/cmd std_msgs/msg/String "{data: 'disarm'}" >/dev/null 2>&1 & P+=($!); done
for p in $(pids swarm/elq_swarm.py); do kill -INT $p; done
for p in "${P[@]}"; do wait $p; done; sleep 1; bash $D/3_check.sh | grep -E "^drone"
