#!/usr/bin/env bash
H="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ORDER="--stagger --takeoff-order drone3,drone2,drone1,drone4 --force"
"$H/run_mission.sh" line_wave -- drone1,drone4,drone2,drone3 --formation line --psi 90 --spacing 0.4 --min-sep 0.25 \
    --height 1.0 --amp 0.12 --freq 0.14 --duration 40 $ORDER
"$H/run_mission.sh" circle_wave -- drone3,drone2,drone1,drone4 --formation circle --radius 0.5 --height 1.0 \
    --speed 0.08 --laps 1 --amp 0.12 --freq 0.14 --slot0 45 $ORDER
"$H/run_mission.sh" line_wave_faults --blackout drone2=15:0.6 --blackout drone3=25:3.0 -- drone1,drone4,drone2,drone3 \
    --formation line --psi 90 --spacing 0.4 --min-sep 0.25 --height 1.0 --amp 0.12 --freq 0.14 --duration 40 $ORDER
