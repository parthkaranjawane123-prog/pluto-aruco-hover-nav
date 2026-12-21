# Pluto swarm: Docker

One image with the whole pipeline: GCS (GUI), Gazebo simulation (1-10 drones), onboard-controller simulation, tests,
and the live-drone tools. Linux (Ubuntu 22.04 or newer).

## 1. Set up (once)

```bash
sudo apt install -y docker.io x11-xserver-utils
sudo usermod -aG docker $USER        # then log out and log back in
cd corona_final                      # this folder
docker/run.sh build                  # builds the image "pluto-swarm" (about 20 min, about 8 GB of disk)
```

Copy to a PC without internet:

```bash
docker/run.sh save                   # writes pluto-swarm.tar
docker/run.sh load                   # on the other PC, in this folder
```

## 2. Run

| What | Command |
|---|---|
| GUI | `docker/run.sh`, then open http://localhost:8000 (user `admin`, password `admin@pluto`) |
| Terminal in the container | `docker/run.sh shell` (a second terminal joins the running container) |
| Stop | `docker/run.sh stop` |
| Other port | `PORT=8001 docker/run.sh` |

Logs written by any run appear on the host in `logs/runtime/docker/`.

## 3. Simulation

In the GUI: **Simulation** tab -> **Gazebo** -> number of drones (1-10) -> **Start configuration** -> **Line** (Task 1)
or **Circle** (Task 2) -> **Start**. The **Built-in** source runs the fast simulator without Gazebo.

In `docker/run.sh shell` (the folder is `/opt/pluto`):

| What | Command |
|---|---|
| Gazebo for the GCS, N drones, no window | `ros2 launch pluto_swarm gcs.launch.py drones:=8 gui:=false` |
| Task 1 in Gazebo | `ros2 launch pluto_swarm line.launch.py` |
| Task 2 in Gazebo | `ros2 launch pluto_swarm circle.launch.py` |
| Task 1, sim-to-real setup | `sim/sim2real/run_mission.sh line_wave -- drone1,drone4,drone2,drone3 --formation line --psi 90 --spacing 0.4 --min-sep 0.4 --height 1.0 --amp 0.12 --freq 0.14 --duration 40 --stagger --force` |
| Task 2, sim-to-real setup | `sim/sim2real/run_mission.sh circle_wave -- drone3,drone2,drone1,drone4 --formation circle --radius 0.5 --height 1.0 --speed 0.08 --laps 1 --amp 0.12 --freq 0.14 --stagger --force` |
| Onboard controller in the loop (no Gazebo) | `python3 sim/elq/swarm_sim.py --formation line --n 4` (or `--formation circle`) |
| Tests | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest sim/tests -q` |

The GCS Gazebo runs on simulated time (`ELQ_SIM_TIME=1`, set by `gcs.launch.py`), so 8-10 drones fly correctly even
when Gazebo runs slower than real time.

## 4. Live drones

PC on the drones' Wi-Fi router; phone on USB with tethering on and the Shape Cam app open
(`localization/phone/shapecam.apk`).

| What | Command |
|---|---|
| GUI | **Live** tab -> **Connect to all drones** -> **Start configuration** -> Line / Circle |
| Camera and links | `bash scripts/0_relay_start.sh && bash scripts/1_bridge_start.sh && bash scripts/2_links_start.sh && bash scripts/3_check.sh` |
| Task 1 | `bash scripts/8_line_wave.sh` (`DRY=1` = plan and checks only) |
| Task 2 | `bash scripts/10_circle4_wave.sh` |
| Land / stop all | `bash scripts/5_land.sh` / `bash scripts/7_stop_all.sh` |

Drone IPs: `config/drones/`. Step by step: `docs/rerun_line_wave.md`, `docs/rerun_circle_wave.md`.

## Notes

- Live drones need Linux: the container uses the host network and USB.
- Gazebo and RViz windows use the host display (X11); `docker/run.sh` allows it with `xhost`.
