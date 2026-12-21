#!/bin/bash
set -e
IMG=${IMG:-pluto-swarm}
NAME=pluto-swarm
cd "$(dirname "$(readlink -f "$0")")/.."

running() { docker ps --format '{{.Names}}' | grep -qx "$NAME"; }

start() {
  xhost +local:root >/dev/null 2>&1 || echo "note: xhost not found ( apt install x11-xserver-utils ): Gazebo / RViz windows may not open"
  local gpu=(); [ -e /dev/dri ] && gpu=(--device /dev/dri)
  mkdir -p "$PWD/logs/runtime/docker"
  exec docker run --rm -it --name "$NAME" \
    --network host --ipc host --privileged -v /dev/bus/usb:/dev/bus/usb "${gpu[@]}" \
    -e DISPLAY="${DISPLAY:-:0}" -e PORT="${PORT:-8000}" -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$PWD/logs/runtime/docker:/data" \
    "$IMG" "$@"
}

case "${1:-gui}" in
  build) exec docker build -t "$IMG" . ;;
  gui)   running && { echo "already running: http://localhost:${PORT:-8000}  ( docker/run.sh stop )"; exit 0; }
         start gui ;;
  shell) if running; then exec docker exec -it "$NAME" /opt/pluto/docker/scripts/entrypoint.sh shell; fi
         start shell ;;
  stop)  docker stop "$NAME" ;;
  save)  f=${2:-pluto-swarm.tar}; echo "writing $f ( several GB )..."; docker save "$IMG" -o "$f"; ls -lh "$f" ;;
  load)  docker load -i "${2:-pluto-swarm.tar}" ;;
  *)     start "$@" ;;
esac
