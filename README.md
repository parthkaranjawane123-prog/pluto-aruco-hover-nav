# Pluto Indoor ArUco Hover & Waypoint Navigation

GPS-free indoor hover-lock and multi-tag waypoint navigation for a **Pluto (`PRIMUS_X2_v1`)** drone running custom **`ws28py`** firmware, using a downward-facing **800TVL wide-angle analog FPV camera** (`640×480` USB capture) and the onboard **VL53L1X Time-of-Flight (ToF)** sensor.

Lateral control (Roll, Pitch, and hover-only Yaw) runs on the host PC in Python + OpenCV, while altitude hold runs onboard the flight controller via MSP 227 (`set_height`).

---

## Repository Structure

| Folder | Description |
|---|---|
| [`land_aruco_hover/`](land_aruco_hover/) | **Active project** — Flask web dashboard, ArUco hover PID, IMU tilt compensation, hover-only yaw lock, indoor waypoint loop, blind-step search, and standalone `10 cm` marker research tools. |
| [`firmware_ws28py/`](firmware_ws28py/) | Custom `ws28py` MagisV2 firmware (`PlutoPilot.cpp` + compiled `.hex`) streaming `20 Hz` `TOF <mm>` and `ATT <roll_ddeg> <pitch_ddeg>` telemetry over Wi-Fi (`192.168.4.1:23`). |
| [`best_aruco_hover/`](best_aruco_hover/) | Preserved checkpoint for single-tag hover stability (**96.0%** both axes within `±40 px`, avg error `17.1 px` X / `14.0 px` Y in `flight_20261216_143403.log`). |
| [`aruco_15cm_loop_checkpoint/`](aruco_15cm_loop_checkpoint/) | Preserved checkpoint for 15 cm `0 → 1 → 2` waypoint looping with overtime wait and web UI. |
| [`final_pipeline/`](final_pipeline/) | Earlier pipeline snapshot. |
| `7882/` | Archived reference material (`.tar.gz` ignored by Git). |

---

## Key Features (`land_aruco_hover/`)

### 1. Stable ArUco Hover Control
- **Custom Firmware Telemetry (`20 Hz`)**: `pluto_link.py` parses both `TOF <mm>` and onboard IMU `ATT <roll_ddeg> <pitch_ddeg>` lines without blocking (`select.select` + `_rx_lock`), polled at `40 Hz` in `telemetry.py`.
- **IMU Tilt Compensation**: Subtracts apparent pixel shift caused by drone tilt (`TILT_COMP_ENABLED = True`, `TILT_SIGN_ROLL = -1`, `TILT_SIGN_PITCH = -1`, clamped to `±60 px`).
- **Height Scaling**: Normalizes pixel errors by current ToF altitude relative to `HEIGHT_REF_CM = 80 cm`.
- **2-State Alpha-Beta Filter + Latency Lead**: Smooths velocity for derivative braking (`AB_ALPHA = 0.55`, `AB_BETA = 0.14`, `LATENCY_LEAD_SEC = 0.08`) to compensate analog FPV pipeline lag.
- **Soft Deadzone & Dynamic Braking**: Keeps gentle centering inside `±12 px` (`SOFT_DEADZONE_P_FRAC = 0.25`) and boosts D-braking (`BRAKE_KD_MULT = 1.4`) when approaching center fast.
- **Integral Anti-Windup & Carry-Over**: Freezes integral accumulation when saturated or in transit, decays gently when contained (`0.998`), and keeps `85%` of trim integral across brief marker losses.
- **Two-Pass Glare/Blur Fallback**: If standard `DICT_4X4_50` detection misses the target marker, `vision.py` runs a gamma-darkened unsharp-masked second pass and merges newly found markers.

### 2. Hover-Only Yaw Lock (180° Capable)
- **No yawing while travelling**: Outside `±80 px` (`YAW_ALIGN_BOX_PX`), `pid.pause_yaw_hold()` sends neutral yaw (`RC_NEUTRAL + YAW_TRIM`) so Roll/Pitch fly straight toward the next tag without twisting body axes.
- **Aligns during hover**: Once inside `±80 px`, `pid.run_yaw_hold()` rotates the drone to match the tag's orientation (`INVERT_YAW = True`, `KP_YAW = 0.90`, `KD_YAW = 0.22`, `HOVER_YAW_MAX_ADJUST = 60`).
- **180° Turn-Direction Latch**: When `|angle| >= 150°`, locks turn direction (`+1` or `-1`) until `|angle| <= 120°`, preventing `±179°` flip-flop oscillation from noisy corners.

### 3. Indoor Waypoint Navigation & Blind Search
- Configurable **`DICT_4X4_50` (15 cm)** route via Web UI (`WAYPOINT_IDS = [0, 1, 2]`, add/remove/reorder tags live).
- **Per-tag settings**: hold duration (`WAYPOINT_HOLD_SECS`, default `5.0 s`), next search direction (`wait`, `forward`, `backward`, `left`, `right`), and signed step distance in cm (`WAYPOINT_STEP_DIST_CM`, default `+100 cm`).
- **Blind-Step `SEARCH`**: If the next tag is not in the camera FOV after completing hold time, flies in the configured direction for up to `abs(dist_cm) / 100 * NAV_SEC_PER_100CM` seconds and locks immediately upon detection.
- **Overtime Hold**: If direction is `wait` and the next tag isn't visible yet, holds over the current tag while displaying `OVERTIME` on the video feed.
- **Loop Counter & Auto-Land**: Set `WAYPOINT_MAX_LOOPS = 0` for infinite looping, or `N` to automatically land on completion of the `N`-th loop.
- **Non-Resetting Live Updates**: Editing `/api/waypoints` live keeps the active tag, hover dwell timer, overtime state, and loop count intact unless the currently active tag is removed.

### 4. Web Dashboard (`web_app.py`)
- Live annotated MJPEG feed (`/video_feed`) with crosshair, waypoint box, hover timer / overtime status, and control telemetry.
- Flight controls (`takeoff`, `land`, `disarm`, manual nudges, target altitude).
- Live PID & trim tuning (`/api/tuning`) — updates smoothly without resetting ongoing hover.
- Route builder (`/api/waypoints`) with loop counter and per-tag hold/direction/distance controls.
- Safety guards: `clear_command_queue()` on disarm and a `3.0 s` post-takeoff grace period before ToF-stale auto-land.

### 5. Standalone `10 cm` Marker Tools (Experimental)
Because `10 cm` markers are only `~19 px` wide at `120 cm` altitude on a `640×480` analog feed, standard ArUco detection fails. Standalone research scripts are included in `land_aruco_hover/`:
- `card_id.py` — white-card candidate detector + blurred `DICT_4X4_50` template matcher with overlap deduplication and precomputed templates.
- `tiny_wp_nav.py` — dry-run (`DRY_RUN = True`) multi-marker 3-read confirmer, search timeout, and black/frozen frame rejection.
- `record_raw.py` — raw MJPG video recorder without overlays.

---

## Hardware & Requirements

- **Drone**: Pluto (`PRIMUS_X2_v1`) flashed with [`firmware_ws28py/ws28py_PRIMUS_X2_v1_lasers.hex`](firmware_ws28py/ws28py_PRIMUS_X2_v1_lasers.hex) (built from `PlutoPilot.cpp`).
- **Camera**: Downward-facing 800TVL wide-angle analog FPV camera + USB capture dongle (`640×480`).
- **Markers**: `DICT_4X4_50`, `15 cm` black square size (flight altitude `120 cm`).
- **Python 3.12** with:
  - `opencv-python` (with `cv2.aruco`)
  - `numpy`
  - `plutocontrol`
  - `flask`
- **`ffmpeg`** on `PATH` (for `--source usb`).

---

## Quick Start

1. Connect your PC to the Pluto drone Wi-Fi (`192.168.4.1`) and plug in the FPV USB capture dongle.
2. Verify ToF telemetry without arming motors:
   ```powershell
   python land_aruco_hover\check_tof.py
   ```
3. Launch the web dashboard:
   ```powershell
   python land_aruco_hover\web_app.py --source usb --usb-device 1 --auto-start
   ```
   *(Or run `land_aruco_hover\start_web.bat`.)*
4. Open `http://127.0.0.1:5000` in your browser.

For full keyboard controls, CLI flags, and REST API details, see [`land_aruco_hover/README.md`](land_aruco_hover/README.md).

---

## Notes
- On `PRIMUS_X2_v1` / `ws28py`, `pluto.get_battery()` readings can be erratic, so `BATT_SCALE_ENABLED` is kept `False`.
- Flight logs (`flight_logs/`), captured images (`captures/`), and video recordings (`*.mp4`, `*.avi`) are excluded via `.gitignore`.
- Make sure to use the Python environment that has `cv2` and `plutocontrol` installed (e.g. Python 3.12).
