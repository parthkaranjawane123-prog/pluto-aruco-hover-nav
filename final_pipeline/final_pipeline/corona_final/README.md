# Pluto synchronized multi-drone swarm

A swarm platform for Pluto 1.2 drones (Magis V2 firmware) built for the Drona Aviation swarm challenge.
It flies **Task 1: line formation with a travelling wave** and **Task 2: circular formation with synchronized Z
oscillation**, with an overhead phone camera for external positioning, onboard Kalman filtering + LQR for drift
correction, and one shared start time for synchronization. Everything is configured by drone count: 4 in the demo,
up to 10 without code changes (the Gazebo launch spawns 1-10).

## Layout

| Path | Contents |
|---|---|
| [swarm/](swarm/) | formation generation (line, circle, N drones), slot assignment, synchronized trajectories, mission runner |
| [control/](control/) | onboard estimator + LQR firmware module (drift correction), per-drone links (MSP over Wi-Fi), LQR design |
| [localization/](localization/) | Shape Cam phone app (marker detection, drone ID), relay and ROS bridge (camera-to-arena mapping), stale-pose handling |
| [safety/](safety/) | index of every check: pre-flight validation, separation, boundary, localization / link loss |
| [monitoring/](monitoring/) | Pluto GCS (live 3D view with inter-drone distances, trajectories, targets, errors, alerts), RViz views, analysis |
| [sim/](sim/) | Gazebo SITL (ROS 2), onboard-code-in-the-loop swarm simulation, tests |
| [config/](config/) | drone IDs and IPs, formation defaults, controller parameters, arena, thresholds |
| [scripts/](scripts/) | hardware flight steps (relay, bridge, links, check, Task 1, Task 2, land) |
| [logs/](logs/) | physical flight logs, 27 Nov 2026 |
| [report/](report/) | technical and performance reports |
| `Dockerfile`, [docker/](docker/) | image definition and run scripts; `requirements.txt` = Python dependencies |

## Setup (Docker, any Ubuntu PC)

```bash
sudo apt install -y docker.io x11-xserver-utils
sudo usermod -aG docker $USER            # log out and back in
docker/run.sh build                      # once, ~15-25 min
```

## Run

```bash
docker/run.sh                            # GUI: http://localhost:8000  ( admin / admin@pluto )
docker/run.sh shell                      # terminal inside the container ( all commands below )
```

### Simulation
| | Command |
|---|---|
| GUI | Simulation tab -> Gazebo -> Start configuration -> **Line** (Task 1) or **Circle** (Task 2), choose the number of drones |
| Task 1, Gazebo ( GCS ) | `source env.sh && ros2 launch pluto_swarm line.launch.py` |
| Task 2, Gazebo ( GCS ) | `source env.sh && ros2 launch pluto_swarm circle.launch.py` |
| Task 1, Gazebo sim-to-real | `sim/sim2real/run_mission.sh line_wave -- drone1,drone4,drone2,drone3 --formation line --psi 90 --spacing 0.4 --min-sep 0.4 --height 1.0 --amp 0.12 --freq 0.14 --duration 40 --stagger --force` |
| Task 2, Gazebo sim-to-real | `sim/sim2real/run_mission.sh circle_wave -- drone3,drone2,drone1,drone4 --formation circle --radius 0.5 --height 1.0 --speed 0.08 --laps 1 --amp 0.12 --freq 0.14 --stagger --force` |
| Onboard controller in the loop | `python3 sim/elq/swarm_sim.py --formation line --n 4` / `--formation circle --n 4` |
| Tests | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest sim/tests -q` |

### Hardware (PC on the drone router, phone on USB with tethering on, Shape Cam app open)
| | Command |
|---|---|
| GUI | Live tab -> Connect to all drones -> Start configuration -> Line / Circle |
| Camera + links | `bash scripts/0_relay_start.sh && bash scripts/1_bridge_start.sh && bash scripts/2_links_start.sh && bash scripts/3_check.sh` |
| Task 1 | `bash scripts/8_line_wave.sh` ( `DRY=1 bash scripts/8_line_wave.sh` = plan and checks only ) |
| Task 2 | `bash scripts/10_circle4_wave.sh` |
| Land / stop | `bash scripts/5_land.sh` / `bash scripts/7_stop_all.sh` |

Drone IPs: `config/drones/`; marker map: `scripts/env.sh`. Full procedure: [docs/rerun_line_wave.md](docs/rerun_line_wave.md),
[docs/rerun_circle_wave.md](docs/rerun_circle_wave.md).

## Without Docker
Ubuntu 22.04 + ROS 2 Humble: `bash scripts/setup.sh --install`, `./build.sh`, `./start_gui.sh`.
