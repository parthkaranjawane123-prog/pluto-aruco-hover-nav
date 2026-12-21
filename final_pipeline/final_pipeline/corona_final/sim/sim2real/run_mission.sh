#!/usr/bin/env bash
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
RUN="$1"; shift
declare -A BLACK=() DRIFT=() STALL=() PUSH=() CUT=()
while [[ $# -gt 0 && "$1" != "--" ]]; do
  if [[ "$1" == "--blackout" ]]; then BLACK["${2%%=*}"]="${2#*=}"; shift 2
  elif [[ "$1" == "--comm-cut" ]]; then CUT["${2%%=*}"]="${2#*=}"; shift 2
  elif [[ "$1" == "--push" ]]; then PUSH["${2%%=*}"]="${2#*=}"; shift 2
  elif [[ "$1" == "--stall" ]]; then STALL["${2%%=*}"]="${2#*=}"; shift 2
  elif [[ "$1" == "--drift" ]]; then DRIFT["${2%%=*}"]="${2#*=}"; shift 2
  else echo "unknown $1"; exit 1; fi
done
shift
OUT="$WS/logs/sim2real/logs/$RUN"; mkdir -p "$OUT"
STAMP=$(date +%Y%m%d_%H%M%S)
export PYTHONNOUSERSITE=1
export PLUTO_DRONES=4 PLUTO_WORLD=sim2real
export IGN_IP=127.0.0.1 GZ_IP=127.0.0.1
if [[ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]]; then
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-43}
set +u; source "$WS/env.sh" >/dev/null; set -u

cleanup() {
  kill -INT ${LINKS:-} 2>/dev/null; sleep 1
  kill ${PLOT:-} ${BRIDGE:-} ${TAGS:-} ${SIM:-} 2>/dev/null; sleep 2
  pkill -f "magis_sitl_node" 2>/dev/null; pkill -f "ign gazebo .*magis_sitl" 2>/dev/null
  pkill -f "apriltag_node" 2>/dev/null; pkill -f "apriltag_pose_bridge" 2>/dev/null; pkill -f "parameter_bridge" 2>/dev/null
}
trap cleanup EXIT

for _ in $(seq 30); do pgrep -f "[m]agis_sitl_node|[i]gn gazebo" >/dev/null || break; sleep 1; done
echo "[$RUN] Gazebo + 4 x MagisV2 3.9.1 SITL"
GZ_ARGS="-s"; [[ "${GUI:-0}" == "1" ]] && GZ_ARGS="-v1"
ros2 launch magis_sitl pluto_sitl.launch.py firmware:=391 msp_tcp_port:=2323 gz_extra_args:="$GZ_ARGS" > "$OUT/sim.txt" 2>&1 & SIM=$!
sleep 30
[[ "${GUI:-0}" == "1" ]] && for p in $(pgrep -f "[i]gn gazebo gui"); do renice -n 10 -p $p >/dev/null; done
CAM=${CAM:-synthetic}
if [[ "$CAM" == "render" ]]; then
  ros2 launch drona apriltag.launch.py image:=/image_raw camera_info:=/camera_info draw:=false view:=false \
      > "$OUT/apriltag.txt" 2>&1 & TAGS=$!
  python3 "$WS/sim/ros/pluto_control/swarm_bridge.py" > "$OUT/bridge.txt" 2>&1 & BRIDGE=$!
fi
sleep 8
LINKS=""
for i in 1 2 3 4; do
  B="${BLACK[drone$i]:-}"; DR="${DRIFT[drone$i]:-}"; SL="${STALL[drone$i]:-}"; PU="${PUSH[drone$i]:-}"; CC="${CUT[drone$i]:-}"
  python3 -u "$HERE/elq_sitl_link.py" --name drone$i --sim pluto_$i --port $((2322 + i)) \
      --params "${PARAMS:-$HERE/real_config/params_0441.yaml}" --log-dir "$OUT" --stamp "$STAMP" --cam-model "$CAM" ${CAM_ARGS:-} ${B:+--pose-blackout $B} ${DR:+--ref-drift $DR} ${SL:+--stall $SL} ${PU:+--push $PU} ${CC:+--comm-cut $CC} \
      > "$OUT/link_drone$i.txt" 2>&1 &
  LINKS="$LINKS $!"
done
sleep 5
[[ "${LIVE:-0}" == "1" ]] && { nice -n 10 python3 "$HERE/live_plot.py" "$OUT" > "$OUT/live_plot.txt" 2>&1 & PLOT=$!; }
echo "[$RUN] runner: elq_swarm.py $*"
if [[ " $* " != *" --sep-floor "* ]]; then
  FLOOR=$(python3 -c "import yaml; print((yaml.safe_load(open('$WS/config/gcs/fleet.yaml'))['gcs'].get('mission_rules') or {}).get('min_spacing_m', ''))" 2>/dev/null)
  [[ -n "$FLOOR" ]] && set -- "$@" --sep-floor "$FLOOR"
fi
python3 -u "${RUNNER:-$WS/swarm/elq_swarm.py}" "$@" > "$OUT/fly.txt" 2>&1
echo "[$RUN] runner exit $?"; tail -5 "$OUT/fly.txt"
sleep 2
[[ "${GUI:-0}" == "1" ]] && { echo "[$RUN] landed - windows stay open ${KEEP_S:-120} s"; sleep ${KEEP_S:-120}; }
