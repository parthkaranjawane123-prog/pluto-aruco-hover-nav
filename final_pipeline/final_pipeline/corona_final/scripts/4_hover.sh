#!/bin/bash
source "$(dirname "$0")/env.sh"
H=${1:-1.0}; HOLD=${2:-15}; [ -n "$3" ] && DRONES="$3"
[ -n "$(pids swarm/elq_swarm.py)" ] && { echo "a flight is already running: bash 5_land.sh first"; exit 1; }
cd $ELQ; T=$(date +%H%M%S)
LIST=$(for n in $DRONES; do printf 'drone%s,' $n; done); LIST=${LIST%,}
if [ $(echo $DRONES | wc -w) -gt 1 ]; then OWN=--own-spots; else OWN=; fi
setsid nohup python3 -u swarm/elq_swarm.py $LIST --formation hover $OWN --height $H --hold $HOLD --cam-x-lim 1.5 --cam-y-lim 1.0 \
  --min-sep 0.45 --force > $D/run_logs/hover_$T.txt 2>&1 < /dev/null &
echo "hover started $(date +%T): $LIST, ${H} m, hold ${HOLD} s, one shared start time. Log: $D/run_logs/hover_$T.txt"
