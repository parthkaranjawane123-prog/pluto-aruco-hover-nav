#!/bin/bash
source "$(dirname "$0")/env.sh"
P=(); for n in $DRONES; do timeout 3 ros2 topic pub --times 3 /drone$n/elq/cmd std_msgs/msg/String "{data: 'land'}" >/dev/null 2>&1 & P+=($!); done
for p in "${P[@]}"; do wait $p; done; echo "land sent $(date +%T)"
T=$(( $(date +%s)+20 ))
until [ $(date +%s) -ge $T ] || ! (for n in $DRONES; do e=$(ls -t $LOGS/*drone${n}_elq.csv | head -1); tail -1 $e | cut -d, -f2; done | grep -q -E "HOLD|MISSION|^LAND$|CLIMB|RAMP"); do sleep 1; done
for p in $(pids swarm/elq_swarm.py); do kill -INT $p; done; sleep 2
P=(); for n in $DRONES; do timeout 3 ros2 topic pub --times 3 /drone$n/elq/cmd std_msgs/msg/String "{data: 'disarm'}" >/dev/null 2>&1 & P+=($!); done
for p in "${P[@]}"; do wait $p; done; bash $D/3_check.sh | grep -E "^drone"
