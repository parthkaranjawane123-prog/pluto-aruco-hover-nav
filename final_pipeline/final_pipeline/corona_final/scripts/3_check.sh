#!/bin/bash
source "$(dirname "$0")/env.sh"
echo "relay $( [ -n "$(pids relay.py)" ] && echo up || echo DOWN ) | bridge $( [ -n "$(pids shapecam_ros_bridge.py)" ] && echo up || echo DOWN ) | links $(pids control/elq_link.py | wc -l)/4"
tail -1 $D/run_logs/bridge.txt 2>/dev/null | cut -c1-200
ok=0
for n in $DRONES; do e=$(ls -t $LOGS/*drone${n}_elq.csv 2>/dev/null | head -1); f=$(ls -t $LOGS/*drone${n}_fc.csv 2>/dev/null | head -1)
  L=$(tail -1 $e 2>/dev/null)
  r=$(echo "$L" | awk -F, -v now=$(date +%s.%N) '{age=now-$1; ok=(NF>20 && $2!="state" && $25!="" && $21!="" && $25+0<150 && $21+0<0.3 && age<15);
      printf "%s | clock %s ms | pose age %s s | pos (%s, %s) | V %s | %s", $2,$25,$21,$5,$6,$29, ok?"READY":(age>=15?sprintf("NO STATUS for %.0f s (drone off or link down; values are old)",age):"NOT READY")}')
  echo "drone$n: params $(grep -c checked $D/run_logs/link_d$n.txt 2>/dev/null) | $r | armed=$(grep ',arm,' $f 2>/dev/null | tail -1 | cut -d, -f3,7)"
  echo "$r" | grep -q "| READY" && ok=$((ok+1)); done
echo "ready: $ok of 4"
