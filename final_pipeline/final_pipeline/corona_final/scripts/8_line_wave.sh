#!/bin/bash
source "$(dirname "$0")/env.sh"
H=${1:-1.0}; SP=${2:-0.5}; AMP=${3:-0.12}; FQ=${4:-0.14}; DUR=${5:-40}; PSI=${6:-0}; CX=${7:-0}; CY=${8:--0.06}; LAT=${9:-0}
[ -n "$(pids swarm/elq_swarm.py)" ] && { echo "a flight is already running: bash 5_land.sh first"; exit 1; }
cd $ELQ; T=$(date +%H%M%S)
LIST=$(for n in $DRONES; do printf 'drone%s,' $n; done); LIST=${LIST%,}
ARGS="$LIST --formation line --height $H --spacing $SP --amp $AMP --freq $FQ --duration $DUR --psi $PSI --cx $CX --cy $CY --lat-amp $LAT \
  --cam-x-lim 1.5 --cam-y-lim 1.0 --min-sep 0.45 --force"
[ "$DRY" = 1 ] && { python3 -u swarm/elq_swarm.py $ARGS --dry-run; exit; }
setsid nohup python3 -u swarm/elq_swarm.py $ARGS > $D/run_logs/linewave_$T.txt 2>&1 < /dev/null &
echo "line wave started $(date +%T): $LIST, ${H} m, spacing ${SP} m, wave ${AMP} m @ ${FQ} Hz for ${DUR} s. Log: $D/run_logs/linewave_$T.txt"
