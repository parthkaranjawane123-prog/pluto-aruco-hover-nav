#!/bin/bash
set -e
source /opt/pluto/env.sh >/dev/null
export DISPLAY="${DISPLAY:-:0}" PLUTO_GCS_PORT="${PORT:-8000}"
mkdir -p /data/gui /data/flight_logs /data/camera /data/fw_backups
mkdir -p /opt/pluto/logs && rm -rf /opt/pluto/logs/runtime && ln -sfn /data /opt/pluto/logs/runtime
case "${1:-gui}" in
  gui)
    ros2 daemon stop >/dev/null 2>&1 || true
    echo "Pluto GCS: http://localhost:$PLUTO_GCS_PORT   ( admin / admin@pluto )"
    cd /opt/pluto/monitoring/gcs/backend
    exec python3 -m uvicorn app.main:app --host 0.0.0.0 --port "$PLUTO_GCS_PORT" ;;
  shell) echo "Pluto swarm: /opt/pluto   ( commands: /opt/pluto/docker/README.md )"; cd /opt/pluto; exec bash ;;
  *) exec "$@" ;;
esac
