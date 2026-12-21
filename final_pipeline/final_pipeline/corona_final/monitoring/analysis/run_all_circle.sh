#!/bin/bash
A=$(cd "$(dirname "$0")" && pwd); cd "$A/../../logs/circle_wave_20261127"; R=analysis_results; mkdir -p $R
run() {
  mkdir -p $R/$1; python3 $A/analyze_circle.py $4 --t0 $6 --mission logs/views/$2/mission_$4.json --flight logs/flight \
    --camera logs/camera/$3 --tag $5 --out $R/$1 > /dev/null && echo "$1 $4: $(grep -o 'x/y error RMS | \*\*[0-9.]* cm' $R/$1/accuracy_$4.md | grep -o '[0-9.]* cm')"; }
run single_drone2_0214 circle_d2_021421 shapecam_single_drone2_0214.jsonl drone2 5 1795725908.700109
run single_drone1_0218 circle_d1_021836 shapecam_single_drone1_0218.jsonl drone1 3 1795726158.770667
run single_drone3_0228 circle_d3_022851 shapecam_single_drone3_0228.jsonl drone3 7 1795726763.332566
run single_drone4_0232 circle_d4_023235 shapecam_single_drone4_0232.jsonl drone4 6 1795726983.217289
for p in 1:3 2:5 3:7 4:6; do run four_r04_0303 circle4_views_030253 shapecam_four_r04_0303.jsonl drone${p%:*} ${p#*:} 1795728835.415222; done
for p in 1:3 2:5 4:6; do run four_r05_0326 circle4_views_032557 shapecam_four_r05_0326.jsonl drone${p%:*} ${p#*:} 1795730192.034699; done
