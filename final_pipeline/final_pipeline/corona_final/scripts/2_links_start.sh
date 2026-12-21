#!/bin/bash
source "$(dirname "$0")/env.sh"
for p in $(pids control/elq_link.py); do kill -INT $p; done
while [ -n "$(pids control/elq_link.py)" ]; do sleep 1; done
mkdir -p $LOGS; cd $ELQ
for n in $DRONES; do P=$PARAMS; [ -f "${PARAMS%.yaml}_drone$n.yaml" ] && P=${PARAMS%.yaml}_drone$n.yaml
  setsid nohup python3 -u control/elq_link.py config/drones/config_drone$n.yaml --params $P --pose-hz 20 --stat-hz 5 \
  --diag-hz 0 --fc-hz 5 --att-always --arm-hz 1 --log-dir $LOGS --raw $( [ "$YAW" = cam ] || echo --cam-yaw-const ) > $D/run_logs/link_d$n.txt 2>&1 < /dev/null & done
T=$(( $(date +%s)+45 )); until [ $(grep -l checked $D/run_logs/link_d?.txt 2>/dev/null | wc -l) -ge 4 ] || [ $(date +%s) -ge $T ]; do sleep 1; done
sleep 8; bash $D/3_check.sh
