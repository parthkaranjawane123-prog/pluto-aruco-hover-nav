#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
if [[ "${1:-}" == "--clean" ]]; then rm -rf build install log; shift; fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
ARGS=(--symlink-install --base-paths sim/ros)
[[ $# -gt 0 ]] && ARGS+=(--packages-select "$@")
mkdir -p logs/runtime/build
colcon --log-base logs/runtime/build build "${ARGS[@]}"
echo "Build done.  Every new terminal:  source $PWD/env.sh"
