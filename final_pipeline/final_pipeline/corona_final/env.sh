PLUTO_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PLUTO_WS
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
unset ROS_LOCALHOST_ONLY
source /opt/ros/humble/setup.bash
if [[ -f "$PLUTO_WS/install/setup.bash" ]]; then
  source "$PLUTO_WS/install/setup.bash"
else
  echo "pluto_ws: not built yet - run $PLUTO_WS/build.sh" >&2
fi
