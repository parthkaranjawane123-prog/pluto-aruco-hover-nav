#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
PORT="${PORT:-8000}"
export PLUTO_GCS_DATA="${PLUTO_GCS_DATA:-$(cd ../.. && pwd)/logs/runtime/gui}"
cd backend

case "${1:-}" in
  setup)
    cd ..
    python3 -m pip install --user -r backend/requirements.txt \
      || python3 -m pip install --user --break-system-packages -r backend/requirements.txt
    if command -v npm >/dev/null; then (cd frontend && npm install && npm run build)
    else echo "npm not found - using the pre-built frontend/dist (that is fine)"; fi
    echo "Setup done. Try:  ./run.sh demo" ;;
  demo)
    export PLUTO_GCS_PING=0 PLUTO_GCS_PORT="$PORT"
    echo "Open  http://localhost:$PORT   (login: admin / admin@pluto)  ->  Simulation tab"
    python3 -m uvicorn app.main:app --host 0.0.0.0 --port "$PORT" ;;
  real)
    command -v ros2 >/dev/null || { echo "ros2 not found - run: source /opt/ros/<distro>/setup.bash (and your workspace)"; exit 1; }
    export PLUTO_GCS_PORT="$PORT"
    echo "Open  http://<this-computer-LAN-IP>:$PORT  ->  Live tab, Connect to all drones"
    python3 -m uvicorn app.main:app --host 0.0.0.0 --port "$PORT" ;;
  dev)
    export PLUTO_GCS_PING=0 PLUTO_GCS_PORT="$PORT"
    python3 -m uvicorn app.main:app --host 0.0.0.0 --port "$PORT" & API=$!
    trap 'kill $API 2>/dev/null' EXIT
    cd ../frontend && npm run dev ;;
  users) python3 manage_users.py list ;;
  *) sed -n '2,8p' "$0" ;;
esac
