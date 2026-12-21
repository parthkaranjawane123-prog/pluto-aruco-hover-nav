# monitoring/ - live visualization and logging

| Path | What |
|---|---|
| `gcs/` | **Pluto GCS** (FastAPI + React): Live / Simulation / Drones / Plan 3D / Network tabs. 3D view of positions, planned vs flown trajectories, targets and **inter-drone distances** (nearest neighbours, in cm; amber below 0.5 m, red below 0.3 m); per-drone error, battery, failsafes; alerts and event log (SQLite). Start: `docker/run.sh`, or `./start_gui.sh` without Docker. Config: `config/gcs/`. |
| `elq_viz_bridge.py` | link status -> `/<drone>/drone/control_state` for the GCS |
| `rviz/` | RViz views: `circle_viz.py` (per drone: plan, flown camera path, reference), `circle4_preview.py` (the planned 4-drone path before flying), `.rviz` layouts. Started by `scripts/11_views.sh`. |
| `analysis/` | post-flight accuracy: `analyze_line_wave.py`, `analyze_circle.py`, `run_all_circle.sh` (camera vs plan, onboard estimate vs reference) |

Live logs: the links write per-drone CSVs to `scripts/flight_logs/` (Docker: `/data/flight_logs`); the GCS keeps its
event log in `/data/gui`. Recorded flights: `logs/`.
