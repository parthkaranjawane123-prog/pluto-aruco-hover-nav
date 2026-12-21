#!/bin/bash
T="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA=${PLUTO_LOGS:-$T/../logs/runtime}
YAW_ARGS=${YAW_CONST:+--yaw-const $YAW_CONST}
IDS=${GCS_TAG_IDS:-3,5,7,6}; NAMES=${GCS_TAG_NAMES:-drone1,drone2,drone3,drone4}
source /opt/ros/humble/setup.bash
pk() { pkill -f "$T/$1" 2>/dev/null; }
pk relay.py; pk shapecam_ros_bridge.py; sleep 1
[ "$1" = stop ] && { echo "stopped"; exit 0; }
IFS=, read -ra I <<< "$IDS"; IFS=, read -ra N <<< "$NAMES"; MAP=""
for k in "${!I[@]}"; do MAP+="${MAP:+,}${I[$k]}:${N[$k]}"; done
R=$DATA/camera/$(date +%Y%m%d_%H%M%S); mkdir -p "$R"; echo "run folder: $R  map: $MAP"
if [ -z "$NO_RELAY" ]; then
  setsid nohup python3 -u $T/relay.py ${RELAY_BIND_IP:+--bind-ip $RELAY_BIND_IP} > $R/relay.txt 2>&1 < /dev/null &
  sleep 2
  if ! kill -0 $! 2>/dev/null; then echo "PHONE CAMERA NOT PUBLISHING: relay: $(tail -1 $R/relay.txt)"; exit 1; fi
fi
setsid nohup python3 -u $T/shapecam_ros_bridge.py --map "$MAP" $YAW_ARGS --log $R/shapecam.jsonl > $R/bridge.txt 2>&1 < /dev/null &
sleep 4
kill -0 $! 2>/dev/null || { echo "PHONE CAMERA NOT PUBLISHING: bridge: $(tail -1 $R/bridge.txt)"; exit 1; }
echo "camera pipeline + RViz running ( Shape Cam relay + bridge )"
