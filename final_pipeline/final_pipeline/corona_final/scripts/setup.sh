#!/bin/bash
cd "$(dirname "$0")/.."; ok=1
say() { printf '%-44s %s\n' "$1" "$2"; }
[ -f /opt/ros/humble/setup.bash ] && say "ROS 2 Humble" "ok" || { say "ROS 2 Humble" "MISSING (apt install ros-humble-ros-base)"; ok=0; }
source /opt/ros/humble/setup.bash 2>/dev/null
for m in rclpy std_msgs geometry_msgs numpy yaml scipy pytest; do
  if python3 -c "import $m" 2>/dev/null; then say "python3: $m" "ok"
  else say "python3: $m" "MISSING"; ok=0
       if [ "$1" = --install ] && [ $m = numpy ]; then python3 -m pip install --user numpy; fi
       if [ "$1" = --install ] && [ $m = yaml ]; then python3 -m pip install --user pyyaml; fi
       if [ "$1" = --install ] && { [ $m = scipy ] || [ $m = pytest ]; }; then python3 -m pip install --user $m; fi; fi
done
command -v adb >/dev/null && say "adb (phone)" "ok" || say "adb (phone)" "not on PATH (Android platform-tools; needed to install the app / keep the screen on)"
command -v gcc >/dev/null && say "gcc (tests: sim/build_lib.sh)" "ok" || say "gcc (tests)" "MISSING (apt install build-essential)"
command -v ip >/dev/null && say "ip (relay finds the tethering link)" "ok" || { say "ip" "MISSING"; ok=0; }
ip -4 -br addr | grep -q '^enx' && say "phone USB tethering link (enx*)" "up: $(ip -4 -br addr | awk '/^enx/{print $3; exit}')" \
  || say "phone USB tethering link (enx*)" "not up yet (plug the phone in, USB tethering on)"
for n in 1 2 3 4; do say "config_drone$n.yaml" "$(grep -E '^\s*ip:' config/drones/config_drone$n.yaml | awk '{print $2}')"; done
echo; [ $ok = 1 ] && echo "Software ready. Next: RERUN_ON_ANOTHER_PC.md step 3 (phone) and step 4 (drones)." || echo "Fix the MISSING lines first."
