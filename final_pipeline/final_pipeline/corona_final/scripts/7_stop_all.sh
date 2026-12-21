#!/bin/bash
source "$(dirname "$0")/env.sh"
bash $D/5_land.sh
for p in $(pids control/elq_link.py) $(pids localization/shapecam_ros_bridge.py); do kill -INT $p; done; sleep 4
echo "links $(pids control/elq_link.py | wc -l), bridge $(pids shapecam_ros_bridge.py | wc -l) left running"
