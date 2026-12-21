#!/bin/bash
source "$(dirname "$0")/env.sh"; source /opt/ros/humble/setup.bash
X="DISPLAY=${DISPLAY:-:1} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
stop() { for p in $(ps -eo pid,comm,args | awk '$2 ~ /^(rviz2|python3)$/ && /rviz2 -d|circle_viz.py|circle4_preview.py/ {print $1}'); do kill $p; done; }
case "$1" in
  stop) stop; echo "views stopped" ;;
  preview) stop; R=$D/run_logs/circle4_preview_$(date +%H%M%S); mkdir -p $R
    cd $ELQ/monitoring/rviz; setsid nohup python3 -u circle4_preview.py --radius 0.5 --height 0.8 --amp 0.08 --waves-per-lap 5 --out $R/planned_missions.json > $R/preview.txt 2>&1 < /dev/null &
    env $X setsid nohup rviz2 -d $ELQ/monitoring/rviz/circle4_preview.rviz > $R/rviz.txt 2>&1 < /dev/null &
    sleep 9; cat $R/preview.txt ;;
  live) stop; R=$D/run_logs/circle4_views_$(date +%H%M%S); mkdir -p $R; echo $R > $D/run_logs/LAST_CIRCLE4_VIEWS
    cd $ELQ/monitoring/rviz
    for n in $DRONES; do setsid nohup python3 -u circle_viz.py drone$n --out $R > $R/viz_d$n.txt 2>&1 < /dev/null &
      env $X setsid nohup rviz2 -d $ELQ/monitoring/rviz/circle_view_drone$n.rviz > $R/rviz_d$n.txt 2>&1 < /dev/null & done
    env $X setsid nohup rviz2 -d $ELQ/monitoring/rviz/circle4_live.rviz > $R/rviz_all.txt 2>&1 < /dev/null &
    sleep 8; echo "live views: $(ps -eo comm,args | awk '$1=="python3" && /circle_viz.py/' | wc -l) viz nodes, $(ps -eo comm | grep -c '^rviz2$') RViz windows. Folder: $R" ;;
  *) echo "usage: bash 11_views.sh preview|live|stop" ;;
esac
