# How to run the system (this PC, no Docker)

No Docker is needed. The `docker/` folder only holds the script that writes the GUI settings
(`docker/gcs_config/`); nothing below starts a container.

All commands are run from this folder:

```bash
cd corona_final   # the repository root
```

---

This package includes the updated camera UI, ShapeCam overlays, run selection/deletion, and prebuilt GUI assets.
Use this folder for every command below. ROS 2 Humble, Gazebo and Python dependencies are required on the host.

## 1. Once: build and prepare

```bash
./build.sh --clean                                      # builds the simulation (~1 min; --clean: the zip carries another PC's build/)
PYTHONNOUSERSITE=1 python3 docker/scripts/make_config.py # GUI settings pointing at this folder
```

GUI Python packages (only if `.venv` does not exist yet):

```bash
python3 -m venv --system-site-packages .venv
PYTHONNOUSERSITE=1 .venv/bin/pip install -r monitoring/gcs/backend/requirements.txt
```

---

## 2. Every new terminal

```bash
cd corona_final   # the repository root
export PYTHONNOUSERSITE=1                          # use the system numpy/scipy (this PC has numpy 2 in ~/.local)
export PATH=$PWD/.venv/bin:$PATH                   # GUI packages
export PLUTO_GCS_CONFIG=$PWD/docker/gcs_config     # GUI settings for this folder
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
       __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json   # Gazebo on the NVIDIA GPU
source /opt/ros/humble/setup.bash
source env.sh
```

---

## 3. The GUI — real drones, built-in simulator and Gazebo in one

```bash
monitoring/gcs/run.sh real
```

If the port is taken or an old GUI / Gazebo is still running, free everything first:

```bash
pkill -INT -f "uvicorn app.main:app"                    # stop every GUI ( 8000, 8001, 8002, 8003 … )
pkill -INT -f "gcs.launch.py"; sleep 5                  # stop the Gazebo the GUIs started
pkill -f "magis_sitl_node|ign gazebo|parameter_bridge"  # anything of Gazebo still left
ss -ltn | grep ':800[0-9] ' || echo "ports free"        # check: should print "ports free"
```

Open **http://localhost:8000** · login **admin / admin@pluto** · stop with **Ctrl-C** in that terminal.
(If port 8000 is taken: `PORT=8001 monitoring/gcs/run.sh real` and open :8001.)
Closing the browser tab does not stop the GUI: just open the address again.

**Phone video and poses**
- Enable USB tethering and start ShapeCam. Use the laptop tethering IP shown in the camera setup as the UDP destination, port `8766`.
- Enter the phone preview address (currently `http://192.168.0.239:8080/`) in the camera slot and click **Apply**. The address is saved; it may change when the phone reconnects.
- **Restart camera** pauses the displayed video and returns to the address box. Only **Apply** resumes video. Pose reception continues.
- The phone labels currently assume a 1920×1080 detection image rotated clockwise into the portrait preview. Changing the phone resolution/orientation requires updating the overlay transform.
- **Runs**: click a row to view it. Click **Delete** to reveal selection controls and **Delete all**. Deleted logs are archived under `logs/runtime/gui/deleted_runs`.

**Real drones — Live tab**
1. Before: drones on and on the drone router (this PC on it too), phone on USB tethering with Shape Cam started.
2. The GUI connects the drones by itself: every drone that answers a ping gets its link, and drones switched on
   later are picked up within ~5 s. Wait until every drone shows **Connected** and a position.
   (**Disconnect drones** pauses this; **Connect to all drones** turns it back on.)
3. **Start configuration** → Line or Circle, drones, spacing / radius, height, wave, speed,
   **Failsafe: minimum inter-drone distance** (off = onboard missions, as on 27 Nov) → **Start**.
4. Emergency: **Land** (hold) or **Cutoff**.

**Drone IPs and tags — change them in the GUI, not in YAML**
- **Drones** page → **Manage fleet** → edit IP / tag, add or remove a drone → **Save**.
- Save stops the GUI's links, writes the settings and reconnects on the new IPs. It is refused during a mission,
  while a drone is armed, or while a link started from a terminal ( section 4 ) holds a drone: stop that first.
- Where it is stored: each drone's IP in `config/drones/config_droneN.yaml` ( the file its link reads, so the GUI and
  the link always use the same address ); tags and the drone list in `docker/gcs_config/fleet.yaml`.
  Re-running `make_config.py` keeps these edits.

**Troubleshooting**
- Drone shows **Lost** although it is on the router: it is not answering ping at its IP ( check the IP in
  Manage fleet, power-cycle the drone ), or its link is not running ( press **Connect to all drones** ).
  Poses from the camera alone do not make a drone online: the GUI needs the link's telemetry.
- **No camera video … Address already in use ( Errno 98 )**: an old camera bridge still holds the port.
  `pkill -f shapecam_ros_bridge; pkill -f localization/relay.py`, then reload the Live tab to start the pose pipeline again. **Restart camera** only resets the video selection.

**Simulation — Simulation tab** (switch **Built-in** / **Gazebo** at the top)
- **Start configuration** → settings → **Start**. Gazebo comes up by itself (~1 min).

---

## 4. Real drones without the GUI: repeat the 27 Nov runs exactly

Phone: `adb install -r localization/phone/shapecam.apk` (once), USB tethering on, Shape Cam → Start,
`adb shell svc power stayon usb`. Drones on their spots.

```bash
bash scripts/0_relay_start.sh      # phone -> camera relay
bash scripts/1_bridge_start.sh     # camera -> drones
bash scripts/2_links_start.sh      # connect the 4 drones, upload parameters
bash scripts/3_check.sh            # wait for "ready: 4 of 4"
```

Task 1 — line wave (drop `--dry-run` to fly):

```bash
python3 -u swarm/elq_swarm.py drone1,drone2,drone3,drone4 --formation line --height 1.0 --spacing 0.5 --amp 0.12 --freq 0.14 --duration 40 --psi 0 --cx 0 --cy -0.06 --lat-amp 0 --cam-x-lim 1.5 --cam-y-lim 1.0 --min-sep 0.45 --force --sep-guard off --dry-run
```

Task 2 — circle wave (drop `--dry-run` to fly):

```bash
python3 -u swarm/elq_swarm.py drone1,drone2,drone3,drone4 --formation circle --radius 0.5 --speed 0.08 --laps 1 --amp 0.08 --waves-per-lap 5 --ramp-v 0 --ramp-w 0 --fixed-slots --land-one-by-one --height 0.8 --cx 0 --cy -0.06 --cam-x-lim 1.5 --cam-y-lim 1.0 --min-sep 0.45 --force --sep-guard off --dry-run
```

During a flight: **Ctrl-C once = all land, twice = motors off.**

```bash
bash scripts/5_land.sh             # land all
bash scripts/6_disarm_NOW.sh       # EMERGENCY motors off
bash scripts/7_stop_all.sh         # end of session
```

Do not fly from the GUI and from these commands at the same time (each starts its own drone links).

---

## 5. Simulation without the GUI

```bash
sim/sim2real/run_all.sh                         # Gazebo: Task 1 + Task 2 + camera / link loss
python3 sim/elq/swarm_sim.py --formation line --n 4      # onboard controller in the loop
python3 sim/elq/swarm_sim.py --formation circle --n 4
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest sim/tests -q   # tests
```

Results summary: `report/SIMULATION_SUMMARY.md`.
