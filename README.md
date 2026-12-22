# Pluto Indoor ArUco Hover & Autonomous Waypoint Navigation

GPS-free indoor precision hover and multi-step ArUco waypoint navigation for a **Pluto (`PRIMUS_X2_v1`)** drone running custom **`ws28py`** firmware, using a downward-facing **800TVL analog FPV camera** (`640×480` USB capture) and the onboard **VL53L1X Time-of-Flight (ToF)** sensor.

Lateral control (Roll, Pitch, and hover-only Yaw), vision tracking, and mission execution run on the host PC in Python + OpenCV with a live Flask dashboard. Altitude hold runs onboard the flight controller via MSP 227 (`set_height`).

---

## System Architecture

```mermaid
flowchart LR
    CAM["Analog FPV Cam (640x480 USB)"] --> VIS["vision.py (ArUco 4x4_50)"]
    VIS --> PID["pid.py (Alpha-Beta PID + Hover Yaw)"]
    PID --> CMD["commands.py (RC / MSP Worker)"]
    CMD --> DRONE["Pluto PRIMUS_X2 (ws28py)"]
    DRONE -->|"20 Hz TOF + ATT"| LINK["pluto_link.py"]
    LINK --> TEL["telemetry.py (40 Hz IMU + Guard)"]
    TEL --> PID
    WEB["web_app.py (Flask Dashboard)"] <--> VIS
    WEB <--> TEL
    WEB <--> CMD
```

---

## Flight-Verified Highlights

| Flight / Checkpoint | Description | X ≤40 px | Y ≤40 px | Both ≤40 px | Yaw Avg | WARNs |
|---|---|---:|---:|---:|---:|---:|
| `best_aruco_hover/` (`143403`) | Single-tag hover benchmark | — (`17.1 px`) | — (`14.0 px`) | **96.0%** | — | — |
| `162926` | Before `INVERT_YAW` fix | 58.4% | 65.3% | 44.7% | 71.0° | 1 |
| `122231` | Before `rcAUX1 = 1900` (MAG/HEADFREE blocked yaw) | 46.8% | 67.9% | 37.4% | stuck `~102°` | 0 |
| `122802` | After `rcAUX1 = 1900` (yaw unlocked) | `avg 34.8 px` | `avg 48.2 px` | 52.8% | `+103° → -17.2°` | — |
| `124846` | Full 7-step route (`wait`, `set_height 100cm`, `overtime`, `photo`, repeat IDs) | 71.4% | 62.7% | 47.1%* | 9.1° | 1 |
| **`134106`** | **3-tag loop (best multi-tag hover-only, `KD` reverted)** | **86.0%**† | **75.3%**† | **65.3%**† *(51.3% all)* | **5.9°** | 2 |
| **`150941`** | **Single-tag `ID 3` + `LAND` (trimmed `R:-11, P:-10`)** | **100.0%**† (`9.2 px`) | **86.4%**† (`25.8 px`) | **86.4%**† *(X:+4 px @ 40 cm)* | 15.7° | 2 |

*\*Includes all 6 inter-tag transitions during the 7-step mission. †Hover-only (`≤80 px` from tag center); `150941` had `0.0%` Roll saturation and `2.3%` Pitch saturation.*

---

## Key Features

### 1. Precision Hover Control (`pid.py`, `vision.py`)
- **20 Hz Onboard Telemetry**: Custom `ws28py` firmware streams `TOF <mm>` and IMU `ATT <roll_ddeg> <pitch_ddeg>` lines parsed without blocking (`select.select` + `_rx_lock`) and polled at `40 Hz`.
- **IMU Tilt Compensation**: Cancels apparent pixel shift caused by drone tilt (`TILT_SIGN_ROLL = -1`, `TILT_SIGN_PITCH = -1`, clamped to `±60 px`).
- **Height Scaling**: Normalizes pixel error relative to `HEIGHT_REF_CM = 80 cm`.
- **2-State Alpha-Beta Filter + Latency Lead**: Smooths velocity for derivative braking (`AB_ALPHA = 0.55`, `AB_BETA = 0.14`, `LATENCY_LEAD_SEC = 0.08`) to compensate analog FPV pipeline delay.
- **Soft Deadzone & Dynamic Braking**: Gentle centering inside `±12 px` (`SOFT_DEADZONE_P_FRAC = 0.25`) and `1.4×` D-braking (`BRAKE_VEL_THRESH = 80.0 px/s`).
- **Integral Anti-Windup & Carry-Over**: Freezes integral when saturated or in transit, decays gently when contained (`0.998`), and retains `85%` across brief marker dropouts.
- **Two-Pass Glare/Blur Fallback**: Runs a gamma-darkened unsharp-masked second pass when glare or motion blur hides the target marker.

### 2. Hover-Only Yaw Lock & Firmware Discovery
- **Root-Cause Fix (`rcAUX1 = 1900`)**: On `Rx_ESP`, `plutocontrol` defaults `rcAUX1 = 1500`, which activates `HEADFREE_MODE` (`1300–1700` in `RxConfig.cpp`) and causes `mw.cpp` to overwrite `rcYaw` with `magHold` unless `|rcYaw - 1500| >= 300`. Setting `pluto.rcAUX1 = 1900` disables both `MAG` (`900–1300`) and `HEADFREE` (`1300–1700`) while keeping `ALT HOLD` (`AUX3 = 1500`), `DEV` (`AUX2 = 1500`), `ARM`, and `ANGLE` (`AUX4 = 1500`) intact.
- **Hover-Only Engagement**: Outside `±110 px` (`YAW_ALIGN_BOX_PX`), `pause_yaw_hold()` commands neutral yaw so Roll/Pitch travel straight without twisting axes. Inside `±110 px`, `run_yaw_hold()` aligns heading to the marker's top edge (or per-step target yaw offset).
- **180° Turn-Direction Latch**: Locks turn direction when `|angle| >= 150°` until `|angle| <= 120°` to prevent `±179°` flip-flop oscillation.

### 3. Step-Indexed Waypoint Missions & Per-Tag Actions
Routes are stored as an ordered list (`WAYPOINT_STEPS`), allowing **repeated tag IDs** with **different actions on each visit** (e.g. `0 → 1 → 2 → 1 → 0 → 2 → 1`):

| Group | Action | Parameter | Behavior |
|---|---|---|---|
| **Move / Wait** | `Wait` | `—` | Hold over current tag (`OVERTIME`) until next tag enters FOV |
| | `Pitch Fwd / Back`, `Roll Left / Right` | signed `cm` | Blind-step search if next tag isn't visible (`-` flips direction) |
| **Tag Action** | `Land` | `—` | Hold for `sec`, then auto-land on this tag |
| | `Take Photo` | `—` | Hold for `sec`, save one photo to `captures/`, then advance |
| | `Set Height` | `20–180 cm` | Applied **immediately during hover** (once per visit via MSP 227), while continuing to hold for `sec` |
| **Yaw Align** | `Yaw Left (-90°)`, `Yaw Right (+90°)`, `Yaw 180°` | `—` | Align to preset angle relative to marker top edge during hover |
| | `Yaw Custom` | `-180..180 deg` | Align to custom angle relative to marker top edge during hover |

- **Loop Counter**: `0` = infinite loop; `N` = complete `N` loops and auto-land.
- **Non-Resetting Live Updates**: Editing `/api/waypoints` mid-flight preserves the active step, hover timer, overtime state, and loop count unless that step's tag is removed.

### 4. Connection Safety & Web Dashboard (`web_app.py`)
- **Live MJPEG Feed (`/video_feed`)** with crosshair, waypoint box, dwell/overtime overlay, and telemetry.
- **Live 2D Hover Radar & Yaw Compass**: Canvas visualization showing real-time `(x_err, y_err)` dot + fading trail inside the `±40 px` green target box, rotating yaw heading arrow, live **`Hover Both ≤40 px %`**, avg pixel error, sample count, and **Reset Stats**.
- **Visual Route Progress Strip**: Live pill chain (`ID0 · WAIT → ID1 · 100cm → ID2 · PHOTO`) highlighting the active step green (or amber during `OVERTIME` / `SEARCH`).
- **Mission Presets (`/api/presets`)**: Save, load, and delete step-indexed routes in `mission_presets.json` with one click (`GET/POST /api/presets`, `DELETE /api/presets/<name>`).
- **Live Tuning (`/api/tuning`)** for PID gains, deadzones, trims, and axis toggles without resetting hover.
- **Disconnect Detection & Safe Reconnect**: After 3 consecutive socket errors (~`3 s`), marks `pluto.connected = False`, clears airborne/hover flags, and keeps background loops alive so **Connect Drone** reconnects cleanly.
- **Arm/Takeoff Guards**: Blocks `takeoff`, `land`, and manual nudge commands whenever disconnected (`HTTP 400`).
- **Disarm & Takeoff Safety**: Clears queued commands on disarm and applies a `3.0 s` post-takeoff grace period before ToF-stale auto-land.

---

## Repository Layout

| Path | Description |
|---|---|
| [`land_aruco_hover/`](land_aruco_hover/) | Active flight controller, web dashboard, PID, vision, telemetry, and `10 cm` marker research scripts (`card_id.py`, `tiny_wp_nav.py`, `record_raw.py`). |
| [`firmware_ws28py/`](firmware_ws28py/) | Custom `ws28py` firmware (`PlutoPilot.cpp`, compiled `.hex`, laser docs). Upstream `ws28py_source/` is excluded via `.gitignore`. |
| [`indoor_nav_v1_checkpoint/`](indoor_nav_v1_checkpoint/) | Preserved checkpoint of the step-indexed navigation + hover-only yaw lock (`rcAUX1 = 1900`) + disconnect/reconnect safety build before dashboard upgrades. |
| [`best_aruco_hover/`](best_aruco_hover/) | Preserved single-tag hover checkpoint (**96.0%** both axes within `±40 px`). |
| [`aruco_15cm_loop_checkpoint/`](aruco_15cm_loop_checkpoint/) | Preserved 15 cm `0 → 1 → 2` loop + overtime checkpoint. |
| [`Pluto_ArUco_Autonomous_Drone_Report.pdf`](Pluto_ArUco_Autonomous_Drone_Report.pdf) | Full engineering report with challenges, telemetry charts, flight comparisons, and final architecture. |
| [`aruco_4x4_id3_15cm_LAND.png`](aruco_4x4_id3_15cm_LAND.png) | Print-ready A4 `15.0 cm × 15.0 cm` `DICT_4X4_50` **ID 3** landing pad marker with bold `LAND` label (`300 DPI`). |
| [`final_pipeline/`](final_pipeline/) | Earlier reference pipeline snapshot. |

---

## Hardware & Requirements

- **Drone**: Pluto (`PRIMUS_X2_v1`) flashed with [`firmware_ws28py/ws28py_PRIMUS_X2_v1_lasers.hex`](firmware_ws28py/ws28py_PRIMUS_X2_v1_lasers.hex)
- **Camera**: Downward-facing 800TVL analog FPV camera + USB capture dongle (`640×480`)
- **Markers**: `DICT_4X4_50`, `15 cm` black square size (typical flight altitude `100–120 cm`)
- **Host Environment**: **Python 3.12** with `opencv-python` (`cv2.aruco`), `numpy`, `plutocontrol`, `flask`, and **`ffmpeg`** on `PATH`

---

## Quick Start

1. Connect your PC to the Pluto drone Wi-Fi (`192.168.4.1`) and plug in the USB FPV capture dongle.
2. Verify ToF telemetry without arming motors:
   ```powershell
   python land_aruco_hover\check_tof.py
   ```
3. Launch the web dashboard:
   ```powershell
   python land_aruco_hover\web_app.py --source usb --usb-device 1 --auto-start
   ```
   *(Or run [`land_aruco_hover/start_web.bat`](land_aruco_hover/start_web.bat).)*
4. Open `http://127.0.0.1:5000` in your browser, click **Connect Drone**, build your route, and fly.

For CLI options, keyboard shortcuts, and API documentation, see [`land_aruco_hover/README.md`](land_aruco_hover/README.md).

---

## Notes
- `pluto.get_battery()` readings are erratic on `PRIMUS_X2_v1` / `ws28py`, so `BATT_SCALE_ENABLED` is kept `False`.
- Flight logs (`flight_logs/`), captured images (`captures/`), and video recordings (`*.mp4`, `*.avi`) are excluded via `.gitignore`.
- Run with your Python 3.12 environment where `cv2` and `plutocontrol` are installed.
