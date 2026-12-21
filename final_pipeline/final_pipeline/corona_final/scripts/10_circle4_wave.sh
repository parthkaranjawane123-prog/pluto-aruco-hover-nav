#!/bin/bash
source "$(dirname "$0")/env.sh"
R=${1:-0.5}; SPD=${2:-0.08}; LAPS=${3:-1}; AMP=${4:-0.08}; K=${5:-5}; H=${6:-0.8}; CX=${7:-0}; CY=${8:--0.06}
[ -n "$(pids swarm/elq_swarm.py)" ] && { echo "a flight is already running: bash 5_land.sh first"; exit 1; }
cd $ELQ; T=$(date +%H%M%S)
LIST=$(for n in $DRONES; do printf 'drone%s,' $n; done); LIST=${LIST%,}
ARGS="$LIST --formation circle --radius $R --speed $SPD --laps $LAPS --amp $AMP --waves-per-lap $K --ramp-v 0 --ramp-w 0 \
  --fixed-slots --land-one-by-one --height $H --cx $CX --cy $CY --cam-x-lim 1.5 --cam-y-lim 1.0 --min-sep 0.45 --force"
[ "$DRY" = 1 ] && { python3 -u swarm/elq_swarm.py $ARGS --dry-run; exit; }
setsid nohup python3 -u swarm/elq_swarm.py $ARGS > $D/run_logs/circle4_$T.txt 2>&1 < /dev/null &
echo "4-drone circle wave started $(date +%T): r ${R} m, ${SPD} m/s, ${LAPS} lap(s), ${K} waves/lap +-${AMP} m, ${H} m. Log: $D/run_logs/circle4_$T.txt"
