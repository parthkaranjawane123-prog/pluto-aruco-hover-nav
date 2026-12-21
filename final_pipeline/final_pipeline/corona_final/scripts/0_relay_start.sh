#!/bin/bash
source "$(dirname "$0")/env.sh"
[ -n "$(pids localization/relay.py)$(pids ' relay.py')" ] && { echo "a relay is already running"; exit 0; }
cd $D && setsid nohup python3 -u $ELQ/localization/relay.py "$@" > run_logs/relay.txt 2>&1 < /dev/null &
sleep 2; cat $D/run_logs/relay.txt
