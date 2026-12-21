D=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ELQ=$(cd "$D/.." && pwd)
LOGS=$D/flight_logs
mkdir -p "$D/run_logs" "$LOGS"
MAP=3:drone1,5:drone2,7:drone3,6:drone4
DRONES="1 2 3 4"
PARAMS=config/params/params_d3_final.yaml
YAW=${YAW:-const}
source /opt/ros/humble/setup.bash >/dev/null 2>&1
pids() { ps -eo pid,args | awk -v s="$1" 'index($0, s) && $2 ~ /python/ {print $1}'; }
