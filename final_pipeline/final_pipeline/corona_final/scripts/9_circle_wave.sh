#!/bin/bash
source "$(dirname "$0")/env.sh"
N=$1; [ -z "$N" ] && { echo "usage: bash 9_circle_wave.sh <drone 1-4> [radius speed laps amp freq height cx cy]"; exit 1; }
R=${2:-0.4}; SPD=${3:-0.08}; LAPS=${4:-1}; AMP=${5:-0.12}; FQ=${6:-0.14}; H=${7:-1.0}; CX=${8:-0}; CY=${9:--0.06}
[ -n "$(pids swarm/elq_swarm.py)" ] && { echo "a flight is already running: bash 5_land.sh first"; exit 1; }
cd $ELQ; T=$(date +%H%M%S)
ARGS="drone$N --formation circle --nearest-slot --radius $R --speed $SPD --laps $LAPS --amp $AMP --freq $FQ --height $H --cx $CX --cy $CY \
  --cam-x-lim 1.5 --cam-y-lim 1.0 --force"
[ "$DRY" = 1 ] && { python3 -u swarm/elq_swarm.py $ARGS --dry-run; exit; }
setsid nohup python3 -u swarm/elq_swarm.py $ARGS > $D/run_logs/circle_d${N}_$T.txt 2>&1 < /dev/null &
echo "circle wave started $(date +%T): drone$N, r ${R} m, ${SPD} m/s, ${LAPS} lap(s), wave ${AMP} m @ ${FQ} Hz, ${H} m. Log: $D/run_logs/circle_d${N}_$T.txt"
