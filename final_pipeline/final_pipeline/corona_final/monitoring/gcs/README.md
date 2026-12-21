# Pluto GCS

Browser ground-control screen for 4 Pluto drones: live camera + AprilTag top-down view, planned vs actual
trajectory, per-drone arming / battery / failsafe status, and diagnostics.
Stack (from the architecture doc): React frontend · FastAPI backend · separate rclpy bridge · WebSocket telemetry ·
MJPEG video · SQLite · YAML config.

```
pluto_gcs/
├── run.sh                      one launcher: setup | demo | real | dev
├── config/                     <- the files you edit
│   ├── fleet.yaml              drones, IPs, topic names, ControlState field mapping, router/SSID, e-stop
│   ├── camera.yaml             arena size, pose topic + transform, image topic
│   └── thresholds.yaml         battery / link / camera / collision alert limits
├── backend/
│   ├── manage_users.py         add / delete GUI logins
│   └── app/
│       ├── main.py             FastAPI app, WebSockets, serves the built frontend
│       ├── api/routes.py       login, system info, events, e-stop, video stream
│       ├── auth/               password hashing, tokens, roles
│       ├── services/state.py   ALL the status / failsafe / alert logic
│       ├── services/pinger.py  ping each drone IP -> latency + loss
│       ├── storage/db.py       SQLite (users, events, audit)
│       ├── websocket/hub.py    browser fan-out
│       └── ros/bridge_node.py  ROS 2 -> backend   |   ros/simulator.py  demo data, no ROS
├── frontend/                   React (Vite). `dist/` is pre-built, so npm is optional
└── docs/                       ros_topic_mapping.md, safety_notes.md
```

## What's new ( graphite redesign )

| Tab | What it does |
|---|---|
| **Live** | Real drones. Big 3D view, overhead camera with each drone's x, y, z drawn on the detection, swarm buttons: **Connect to all drones** ( starts the ROS 2 bridge ), **Start configuration**, Hover all, Emergency land, Cutoff. |
| **Simulation** | The same controls on the built-in simulator ( `gcs.sim.drones` drones, started by the backend ) or on **Gazebo** ( see below ), plus **Restart simulation**. Rehearse here first. |
| **Drones** | One card per drone: status, battery, failsafes, position vs target, yaw; Hover / Land / Cutoff for that drone. Real / Simulation switch in the top bar. |
| **Plan 3D** | Planned trajectories in 3D with the settings they came from. |
| **Network** | Router, links, ROS topics, alerts, event log. |

* **Start configuration** opens a popup: Line / Circle, number of drones, spacing or radius, height, wave amplitude,
  wave period, speed, with a live preview. The drone count goes up to the fleet in use: the drones in `fleet.yaml` on
  Live, `gcs.sim.drones` on the built-in simulator, `gcs.gazebo.max_drones` on Gazebo. With no saved default it starts
  at the size of the real fleet; a count above a fleet's size comes down to it ( 7 on Simulation becomes 4 on Live ).
  Spacing under **15 cm** ( or circle neighbours closer than 15 cm ) and formations that leave the arena are refused,
  in the form and on the server. **Set as default** writes `config/mission.yaml`.
* **Cutoff** ( swarm, per drone, and the top-bar E-STOP ) must be held 1.5 s, then confirmed.
* Commands to **real** drones stay off until `gcs.commands.enabled: true` in `config/fleet.yaml`, after a drone-side
  handler for `/gcs/command` is tested ( `docs/safety_notes.md` ).
* Phones: the layout reflows in portrait and landscape; drag rotates the 3D view, pinch zooms.

## Simulation on Gazebo ( Ubuntu + ROS 2 )

The Simulation tab starts the repository's **sim2real** stack: MagisV2 3.9.1 SITL,
the onboard estimator/LQR port, and the GCS mission runner. The Start configuration's
drone count, spacing/radius, height, amplitude, period and speed are forwarded to it.
The GCS arena bounds also reach the runner's preflight checks and separation guard.

`config/gcs/fleet.yaml` selects `gcs.gazebo.camera_model: synthetic`: the best recorded
camera profile in [the metrics table](../../logs/sim2real/results/metrics_table.md).
It samples Gazebo ground truth with 0.3 mm XY noise, 0.5 mm height noise, 0.5 degree
heading noise, and 20 +/- 3 ms camera latency at 60 Hz. This is a simulated sensor,
not image-based AprilTag detection. The GCS displays the resulting onboard estimate;
stale camera samples stop refreshing its pose indicator. The rendered overhead video
remains available. Set `camera_model: render` to use the original image/AprilTag chain.

**Gazebo failsafe: minimum inter-drone distance** is offered only in Gazebo's Start
configuration. It selects the existing conflict guard, with a 15 cm floor and the
configured arena/height bounds. The switch is ignored on Live and the built-in
simulator; onboard protections and communication-loss checks remain in the runners.

For smooth execution, Gazebo runs at normal CPU priority, each link has one BLAS/OpenMP
worker, and NVIDIA PRIME offload is enabled when its driver is present. Gazebo transport
uses loopback and ROS domain 42. RViz and the extra AprilTag image viewers stay off.
The GCS interpolates only Gazebo drone glyphs over 100 ms between samples; measured
trails, distance values, alerts and control commands are not interpolated.

Build once with `./build.sh` at the repository root, then run `./start_gui.sh`.
Choose Simulation -> Gazebo -> Start configuration. Restart simulation resets Gazebo;
Stop Gazebo releases its resources. `gcs.gazebo.window: false` runs without the separate
Gazebo window if GPU load is an issue.

### Built-in simulation

Line missions keep fixed horizontal slots and delay each vertical wave by
`period_s / drone_count`. Circle missions use one time-shifted 3D trajectory:
`p_i(t) = p_0(t + slot_angle_i * radius / speed)`. Both orbit and height use that
same offset, preserving the entered speed and wave period. A complete orbit is
included in the planned preview. Takeoff and transit from separate pads still
have their own paths. This simulator is a kinematic preview, not flight physics.

Validation: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest sim/tests/test_gcs_simulation.py -q`.
With `env.sh` sourced, `sim/tests/test_gcs_ros_adapter.py` additionally checks pose
publication and camera-loss handling without opening ROS sockets.

## Running on another laptop

### Gazebo laptop ( Ubuntu 22.04 + ROS 2 Humble + Gazebo installed )
```bash
# once, from the repository root
cd corona_final   # the repository root
./build.sh                         # builds sim/ros/ into install/
monitoring/gcs/run.sh setup

# every time: one terminal, from the repository root
source env.sh
monitoring/gcs/run.sh demo
# open http://localhost:8000 -> Simulation -> Gazebo -> Start configuration
```
After changing C++ or firmware under `sim/ros/`, run `./build.sh` again.

### Only viewing ( a laptop or phone on the same Wi-Fi )
Nothing to install: open `http://<GCS-computer-IP>:8000` ( the Network tab shows it; on Windows `ipconfig`, on
Ubuntu `hostname -I` ). If it does not open:
* the GCS computer must allow port 8000: Windows asks once ( allow Python on **Private and Public** networks ),
  Ubuntu with ufw: `sudo ufw allow 8000/tcp`;
* both must be on the same network ( 192.168.0.x and 192.168.0.y ), and the router must not isolate clients
  ( guest networks often do );
* a sign-in lasts 12 hours: after that the page goes back to the sign-in screen; just sign in again.

## Screens
| Tab | Contents |
|---|---|
| **Live view** | Overhead camera (MJPEG, tag detection overlay) next to the top-down arena (drone icons with heading, tag IDs, trails, targets, collision lines). Compact status row for each drone. |
| **Mission** | Banner (line / circle mission, state, "3 of 4 drones", **Replanned 4 → 3** with reason). **Planned** and **Actual** paths side by side. Bottom: one card per drone - armed state, battery, and failsafe chips for **Wi-Fi · Battery · Camera (out / back in) · Controller**. |
| **3D trajectory** | Rotatable 3D box (drag to rotate, scroll to zoom, 3D / Top / Front / Side presets): planned paths dashed, flown paths solid, targets, floor shadow, altitude label on every drone, and an x/y/z readout. Box height: `arena.z_max` in `camera.yaml`. |
| **Diagnostics** | Animated router → drone network map, GCS/LAN IPs, per-drone IP / latency / loss / rates, ROS topic health, active alerts, filterable event log. |
| Header | Interactive router icon (click: SSID, per-drone signal), backend/bridge status, **E-STOP**, user, sign-out. |

## Logins (first run creates these - change them!)
| user | password | role |
|---|---|---|
| admin | admin@pluto | everything |
| operator | operator@pluto | can use E-STOP |
| observer | observer@pluto | view only |

```bash
cd backend
python manage_users.py list
python manage_users.py add alice 'a-strong-password' operator     # also changes an existing password
python manage_users.py del observer
```

## Commands
### A) Try it now with the simulator (no ROS, no drones)
```bash
cd pluto_gcs
./run.sh setup        # once: pip install (no venv needed)
./run.sh demo         # GCS + simulator  ->  http://localhost:8000
```
The demo loops a ~2.5 min scenario: line mission → one drone leaves/returns to the camera → a battery failsafe →
mission replanned 4→3 → Wi-Fi weak/lost → circle mission. Speed it up: `python -m app.ros.simulator --speed 3`.

### B) Real drones (ROS 2 machine connected to the drone Wi-Fi)
```bash
source /opt/ros/<distro>/setup.bash          # and your workspace that defines the pluto message package
cd pluto_gcs
./run.sh setup                               # once
# edit config/fleet.yaml + camera.yaml  (see docs/ros_topic_mapping.md)
./run.sh real
```
Open `http://<GCS-computer-LAN-IP>:8000` from any laptop/phone on the same Wi-Fi (the Diagnostics tab shows this URL).
Manual equivalent, two terminals:
```bash
cd backend && python3 -m uvicorn app.main:app --host 0.0.0.0 --port 8000
cd backend && python3 -m app.ros.bridge_node
```

### C) Editing the UI
```bash
./run.sh dev                      # Vite hot-reload at http://localhost:5173 (uses the simulator)
cd frontend && npm run build      # rebuild frontend/dist for the backend to serve
```

## Where to change things
| I want to… | Edit |
|---|---|
| Add / remove real drones, change IPs, change or reset tags | Drones tab → **Manage fleet** ( writes `drones[]` in `config/fleet.yaml`; drones disconnected; restart the camera after a tag change ) |
| Use my real topic names / drone IPs | `config/fleet.yaml` → `drones[]` |
| Map the real ControlState fields (armed, battery, target…) | `config/fleet.yaml` → `ros.control_state` (run `ros2 interface show …` first) |
| Switch `/whycon/poses` ↔ `/apriltag/poses`, or fix mirrored axes | `config/camera.yaml` → `localization` |
| Pose message isn't a PoseArray | `backend/app/ros/bridge_node.py` → `parse_localization()` |
| Camera topic / compressed image | `config/camera.yaml` → `image` |
| Where the mission/planned paths come from | `config/fleet.yaml` → `ros.mission.topic` (JSON schema in docs) |
| Arena dimensions / home pads | `config/camera.yaml` → `arena` |
| Drones in the built-in simulator / most drones on Gazebo | `config/fleet.yaml` → `gcs.sim.drones` / `gcs.gazebo.max_drones` |
| Gazebo speed limit | `config/fleet.yaml` → `gcs.gazebo.max_speed` |
| Default mission ( formation, drones, sizes, speed ) | **Set as default** in the popup, or `config/mission.yaml` |
| Battery pack voltage range, alert limits | `config/thresholds.yaml` |
| Router name / IP shown | `config/fleet.yaml` → `gcs.router_ip`, `gcs.ssid` |
| Turn on emergency stop | `docs/safety_notes.md` first, then `gcs.estop` |

Restart backend + bridge after any config change. Diagnostics → *ROS 2 topics* shows which topics are live/stale,
which is the quickest way to see a wrong name.

## Requirements
Python 3.10+, packages in `backend/requirements.txt`, ROS 2 (Humble or newer) only for the bridge. Node 18+ only if you
rebuild the frontend. No internet needed at runtime (fonts are system fonts, no CDNs).

Circular missions in all three GCS modes use the nearest whole number of wave crests per lap. Radius and horizontal speed stay as entered; the configuration dialog shows the actual wave period. This makes every drone retrace the same closed 3D curve on every lap. Line missions retain fixed horizontal slots and delayed vertical waves.
