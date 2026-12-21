#!/usr/bin/env bash
H="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
R="$(cd "$H/../.." && pwd)"
export RUNNER=$R/swarm/elq_swarm.py PARAMS=$R/config/params/params_d3_final.yaml
COMMON="--cam-x-lim 1.5 --cam-y-lim 1.0 --min-sep 0.45 --force"
PLUTO_SPAWN_CAM="-0.03,0.21;-0.01,0.75;-0.04,-0.26;-0.02,-0.80" "$H/run_mission.sh" final_line_wave -- \
    drone1,drone2,drone3,drone4 --formation line --height 1.0 --spacing 0.5 --amp 0.12 --freq 0.14 --duration 40 \
    --psi 90 --cx 0 --cy 0 --lat-amp 0 $COMMON
"$H/run_mission.sh" final_circle4 -- drone1,drone2,drone3,drone4 --formation circle --radius 0.4 --speed 0.08 --laps 1 \
    --amp 0.12 --waves-per-lap 5 --ramp-v 0 --ramp-w 0 --fixed-slots --land-one-by-one --height 1.0 --cx 0 --cy -0.06 $COMMON
