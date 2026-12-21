#!/usr/bin/env bash
export DISPLAY="${DISPLAY:-:1}"
ROOT="$(dirname "$(readlink -f "$0")")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${PLUTO_LIVE_DOMAIN:-0}"
[[ -f "$ROOT/install/setup.bash" ]] && source "$ROOT/install/setup.bash"
[[ -n "${ARENA_WS:-}" && -f "$ARENA_WS/install/setup.bash" ]] && source "$ARENA_WS/install/setup.bash" 2>/dev/null
ros2 daemon stop >/dev/null 2>&1 || true
PY="${PY:-python3}"
[[ -z "${VIRTUAL_ENV:-}" && -x "$ROOT/.venv/bin/python" && "$PY" == python3 ]] && PY="$ROOT/.venv/bin/python"
export PLUTO_GCS_PORT="${PORT:-8000}" PLUTO_GCS_DATA="${PLUTO_GCS_DATA:-$ROOT/logs/runtime/gui}"
cd "$ROOT/monitoring/gcs/backend"
( sleep 4; xdg-open "http://localhost:$PLUTO_GCS_PORT" >/dev/null 2>&1 ) &
echo "Open http://localhost:$PLUTO_GCS_PORT  ( admin / admin@pluto )"
exec "$PY" -m uvicorn app.main:app --host 0.0.0.0 --port "$PLUTO_GCS_PORT"
