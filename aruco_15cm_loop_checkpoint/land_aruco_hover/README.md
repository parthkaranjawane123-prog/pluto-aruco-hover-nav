# Pluto Downward ArUco Hover (`land_aruco_hover`)

ArUco marker hover-lock controller for a Pluto drone (`PRIMUS_X2_v1` running `ws28py` firmware) using a downward-facing camera and the onboard downward VL53L1X ToF sensor. Lateral centering (Roll, Pitch, and optional Yaw) is computed on the laptop from ArUco detections, while altitude hold is handled onboard by the firmware via MSP 227 (`set_height`).

## 1. Requirements

- **Python 3** with:
  - `opencv-python` (with `cv2.aruco`)
  - `numpy`
  - `plutocontrol`
  - `flask` (for `web_app.py`)
  - `av` and `plutocam` (only required when using `--source pluto`)
- **`ffmpeg`** in system `PATH` (required when using `--source usb` on Windows/macOS/Linux).

## 2. File Structure

| File | Purpose | Key Functions / Classes |
|---|---|---|
| `main.py` *(entry point — keyboard UI)* | CLI entrypoint, OpenCV display window, keyboard loop, shutdown cleanup | `main()` |
| `web_app.py` *(entry point — web UI)* | Flask web server, MJPEG video stream, REST control/tuning APIs, signal/atexit cleanup | `main()`, `_cleanup()`, `_signal_handler()`, `_start_video_if_needed()`, `_ensure_pluto()`, `_mjpeg_generator()` |
| `check_tof.py` *(utility)* | Standalone ToF sensor checker (no arming/motors) | `main()` |
| `config.py` | All constants, PID/trim/video/ArUco tunables, live tuning updater | `apply_tuning_config()` |
| `state.py` | Shared runtime state, locks, events, queues, telemetry snapshot, key codes | `stop_event`, `video_stop_event`, `command_queue`, `airborne_state`, `hover_state`, `_telemetry_snapshot` |
| `logger.py` | Timestamped console + `.log` file logging and background `.mp4` video writer | `log_event()`, `_video_writer_loop()`, `_close_video_writer()` |
| `pluto_link.py` | `Pluto` subclass parsing `TOF <mm>` / `LASERS` debug lines and sending MSP 227 | `PlutoWithToF`, `TOF_MM_PATTERN`, `LASER_STATUS_PATTERN` |
| `camera.py` | Video capture loops for USB (`ffmpeg`) and Pluto camera module (`plutocam` + `av`) | `usb_video_loop()`, `video_loop()`, `_list_dshow_video_devices()`, `_resolve_windows_device_name()`, `_drain_ffmpeg_errors()` |
| `commands.py` | RC/MSP command helpers, command worker thread, pulse timers, altitude setpoints | `command_worker()`, `set_rc_axis()`, `neutralize_rc_axes()`, `pulse_command()`, `trigger_auto_takeoff()`, `trigger_auto_land()`, `get_target_altitude()`, `set_target_altitude()`, `adjust_target_altitude()`, `capture_photo()` |
| `pid.py` | PID state, axis PID controller, yaw wrap/hold, smooth release ramp | `run_axis_pid()`, `run_yaw_hold()`, `_wrap_angle_deg()`, `release_auto_hold()`, `_slew_limit()`, `_integrate_with_antiwindup()`, `_reset_pid_state()` |
| `telemetry.py` | Telemetry polling loop, ToF staleness guard, web telemetry snapshot builder | `telemetry_loop()`, `get_telemetry_snapshot()` |
| `vision.py` | ArUco detector configuration, marker annotation, detection/control loop | `create_aruco_detector()`, `detect_and_annotate()`, `detection_loop()` |

### Dependency Order
`config.py` and `state.py` (no project imports) → `logger.py` → `pluto_link.py` → `camera.py` → `commands.py` → `pid.py` → `telemetry.py` → `vision.py` → `main.py` / `web_app.py`.

---

## 3. How to Run

### Web UI (`web_app.py`)
```powershell
python "land_aruco_hover\web_app.py" --source usb --usb-device 0 --auto-start
```
*(You can also run `land_aruco_hover\start_web.bat`, which executes `python web_app.py --source usb --usb-device 0 %*`.)*

| CLI Argument | Default | Description |
|---|---|---|
| `--host` | `"127.0.0.1"` | Host address for the Flask server |
| `--port` | `5000` | Port for the Flask server |
| `--source` | `"usb"` | Video/control mode: `"usb"` or `"pluto"` |
| `--usb-device` | `"0"` | USB device index or DirectShow/V4L2 device name |
| `--auto-start` | `False` | Start video and detection immediately on launch |
| `--no-browser` | `False` | Do not automatically open the browser on startup |

### Keyboard / OpenCV UI (`main.py`)
```powershell
python "land_aruco_hover\main.py" --source usb --usb-device 0
```

| CLI Argument | Default | Description |
|---|---|---|
| `--source` | `"usb"` | Video/control mode: `"usb"` or `"pluto"` |
| `--usb-device` | `"0"` | USB device index or device name |

### Connection Notes
- **`--source usb` (default):** Video comes from a USB capture device (`ffmpeg` `dshow` on Windows, `avfoundation` on macOS, `v4l2` on Linux). Connect your laptop to the **drone's own Wi-Fi (`192.168.4.1`)**.
- **`--source pluto`:** Video comes from the Pluto camera module (`LWDrone` + `av`), and `pluto.cam()` switches control to the **camera module's Wi-Fi (`192.168.0.1`)**.

---

## 4. Keyboard Controls (`main.py`)

| Key | Action |
|---|---|
| `SPACE` | Arm and takeoff (`trigger_auto_takeoff()`) |
| `X` | Land (`trigger_auto_land()`) |
| **`Z`** | **Emergency motor cut** (clears airborne/hover flags, neutralizes Roll/Pitch/Yaw, calls `disarm`) |
| `W` / `S` | Manual forward / backward pitch pulse (`0.15 s`) |
| `A` / `D` | Manual left / right roll pulse (`MANUAL_ROLL_PULSE_DURATION = 0.15 s`) |
| `UP` / `DOWN` arrows | Adjust target altitude `+5 cm` / `-5 cm` (MSP 227 `set_height`) |
| `LEFT` / `RIGHT` arrows | Manual yaw left / right pulse (`0.2 s`) |
| `J` / `L` / `K` | Live `YAW_TRIM` `-10` / `+10` / reset to `0` |
| `P` | Capture photo to `captures/` |
| `Q` | Quit (triggers `finally` landing/cleanup if airborne) |

---

## 5. Web UI (`web_app.py`)

| Route | Method | Purpose |
|---|---|---|
| `/` | `GET` | Serves `templates/index.html` (Flight & Hover, Sensors, and Tuning tabs) |
| `/video_feed` | `GET` | Live MJPEG stream of annotated frames (or placeholder JPEG if no frame yet) |
| `/api/devices` | `GET` | Lists Windows DirectShow video devices (`index`, `name`) |
| `/api/state` | `GET` | Returns full telemetry, laser status, logs, and tuning snapshot (`get_telemetry_snapshot`) |
| `/api/connect` | `POST` | Starts video if needed, connects to Pluto, enables Dev Mode, applies initial neutral/trim RC |
| `/api/start_video` | `POST` | Starts or restarts the video thread on the selected `source` and `usb_device` |
| `/api/command` | `POST` | Executes `"takeoff"`, `"land"`, `"disarm"`, `"photo"`, `"forward"`, `"backward"`, `"left"`, `"right"`, `"left_yaw"`, `"right_yaw"`, or `"yaw_trim_reset"` |
| `/api/set_height` | `POST` | Sets target altitude via `height_cm` or `delta_cm` (sends MSP 227 `set_height`) |
| `/api/tuning` | `POST` | Updates PID gains, deadzones, trims, and flags live via `config.apply_tuning_config()` |

---

## 6. Marker Actions

- **Dictionary:** `cv2.aruco.DICT_4X4_50`
- **Marker ID:** `0` (`MARKER_ACTIONS = {0: "auto_hold"}`)
- **Configured marker size:** `MARKER_SIZE_MM = 100.0` (defined in `config.py`; not currently used in control math)
- **What ID `0` does:**
  - When `AUTO_ACTIONS_ENABLED` is `True` and ID `0` is detected while `airborne_state["airborne"]` is `True`, it drives Roll, Pitch, and (if enabled) Yaw to center the drone over the marker.
  - On the ground (`airborne == False`), it draws the detection overlay and resets PID state without driving Roll/Pitch/Yaw.
  - Takeoff, land, and disarm are only triggered manually from the Web UI or keyboard.

---

## 7. Control Logic & Tunables (`config.py`)

- **Image X error** (`frame_w / 2.0 - mc_x`, negated if `INVERT_ROLL`) → **Roll** (`rcRoll`)
- **Image Y error** (`mc_y - frame_h / 2.0`, negated if `INVERT_PITCH`) → **Pitch** (`rcPitch`)
- **Marker top-edge angle** (`atan2(dy, dx)`) → **Yaw** (`rcYaw`, **disabled by default** via `YAW_HOLD_ENABLED = False`)
- **Altitude** → Managed onboard by `ws28py` VL53L1X altitude hold via MSP 227 (`set_height`)

### `config.py` Tunables

| Name | Default | Unit | Meaning |
|---|---|---|---|
| `TELEMETRY_PRINT_INTERVAL` | `1.0` | s | Interval between telemetry polls and `[TELEM]` logs |
| `TOF_MAX_AGE_SEC` | `1.3` | s | Max allowed ToF sample age while airborne before auto-land |
| `RAW_DEBUG_DUMP` | `False` | bool | Print raw `$D`/serial debug bytes from Pluto |
| `CTRL_LOG_INTERVAL_SEC` | `0.20` | s | Minimum interval between `[CTRL]` log lines |
| `FRAME_STALE_SEC` | `1.0` | s | Video age threshold before releasing auto-hold |
| `VIDEO_SOURCE` | `"usb"` | str | Default video/control source (`"usb"` or `"pluto"`) |
| `USB_DEVICE` | `"0"` | str | Default USB camera index or device name |
| `USB_WIDTH` | `640` | px | USB capture width |
| `USB_HEIGHT` | `480` | px | USB capture height |
| `USB_FPS` | `30` | fps | USB capture frame rate |
| `DISPLAY_WIDTH` | `720` | px | OpenCV display window width in `main.py` |
| `DICT_NAME` | `DICT_4X4_50` | enum | OpenCV ArUco dictionary |
| `MARKER_SIZE_MM` | `100.0` | mm | Physical marker side length (currently unused) |
| `MARKER_ACTIONS` | `{0: "auto_hold"}` | dict | Mapping of marker IDs to actions |
| `AUTO_ACTIONS_ENABLED` | `True` | bool | Master enable for ArUco hover control |
| `TARGET_ALTITUDE_CM` | `80` | cm | Initial/current MSP 227 height target |
| `MIN_TARGET_ALTITUDE_CM` | `20` | cm | Lower clamp for `set_target_altitude()` |
| `MAX_TARGET_ALTITUDE_CM` | `180` | cm | Upper clamp for `set_target_altitude()` |
| `RC_NEUTRAL` | `1500` | PWM | Neutral RC stick value |
| `RC_MIN` / `RC_MAX` | `1200` / `2000` | PWM | Hard RC output clamp |
| `PITCH_TRIM` / `ROLL_TRIM` / `YAW_TRIM` | `0` / `0` / `0` | PWM | Software trim offsets added to neutral |
| `INVERT_ROLL` / `INVERT_PITCH` | `False` / `False` | bool | Flip X or Y error sign if camera is rotated |
| `ROLL_HOLD_ENABLED` / `PITCH_HOLD_ENABLED` | `True` / `True` | bool | Enable Roll and Pitch PID loops |
| `YAW_HOLD_ENABLED` | `False` | bool | Enable Yaw alignment loop |
| `KP_ROLL` / `KI_ROLL` / `KD_ROLL` | `0.55` / `0.025` / `0.38` | PWM/px | Roll PID gains |
| `ROLL_DEADZONE_PX` | `12.0` | px | Roll deadzone (zeros P effective error and D-term) |
| `ROLL_DERIV_FILTER` | `0.30` | ratio | Low-pass filter weight on Roll derivative |
| `HOVER_ROLL_MAX_ADJUST` | `48` | PWM | Max Roll PID adjustment from neutral+trim |
| `INTEGRAL_ROLL_MAX` | `800.0` | px·s | Max Roll integral accumulator |
| `KP_PITCH` / `KI_PITCH` / `KD_PITCH` | `0.55` / `0.025` / `0.38` | PWM/px | Pitch PID gains |
| `PITCH_DEADZONE_PX` | `12.0` | px | Pitch deadzone (zeros P effective error and D-term) |
| `PITCH_DERIV_FILTER` | `0.30` | ratio | Low-pass filter weight on Pitch derivative |
| `HOVER_PITCH_MAX_ADJUST` | `48` | PWM | Max Pitch PID adjustment from neutral+trim |
| `INTEGRAL_PITCH_MAX` | `800.0` | px·s | Max Pitch integral accumulator |
| `KP_YAW` / `KD_YAW` | `0.60` / `0.15` | PWM/deg | Yaw PD gains |
| `YAW_DEADZONE_DEG` | `5.0` | deg | Yaw deadzone |
| `YAW_DERIV_FILTER` | `0.40` | ratio | Low-pass filter weight on Yaw derivative |
| `HOVER_YAW_MAX_ADJUST` | `25` | PWM | Max Yaw PD adjustment |
| `INTEGRAL_DECAY_WHEN_CONTAINED` | `0.995` | ratio/frame | Integral decay factor while inside deadzone |
| `RC_SLEW_MAX_PER_SEC` | `450.0` | PWM/s | Max rate of change of PID output |
| `HOVER_MAX_MISSED_FRAMES` | `10` | frames | Missed frames before releasing hover hold |
| `RELEASE_RAMP_STEPS` / `RELEASE_RAMP_STEP_SEC` | `5` / `0.03` | steps / s | Smooth ramp steps and step delay on release |
| `PULSE_DURATION` | `0.2` | s | Default manual nudge pulse duration |
| `MANUAL_ROLL_PULSE_ADJUST` | `50` | PWM | Manual A/D roll pulse offset |
| `MANUAL_ROLL_PULSE_DURATION` | `0.15` | s | Manual A/D roll pulse duration |

### Tuning Tips
- **Drone flies away from marker on X or Y:** Toggle `INVERT_ROLL` or `INVERT_PITCH` in the **Tuning** tab.
- **Steady diagonal offset over the tag:** Let `KI_ROLL` / `KI_PITCH` (`0.025`) build up, or add a small `ROLL_TRIM` / `PITCH_TRIM` offset.
- **Fast back-and-forth oscillation over center:** Increase `KD_ROLL` / `KD_PITCH` slightly or lower `KP_ROLL` / `KP_PITCH`.
- **Sluggish centering far from tag:** Increase `HOVER_ROLL_MAX_ADJUST` / `HOVER_PITCH_MAX_ADJUST` (or `RC_SLEW_MAX_PER_SEC`).

---

## 8. Safety Features

- **Stale-video release:** If no new frame arrives for `FRAME_STALE_SEC` (`1.0 s`), `detection_loop` logs a warning and calls `release_auto_hold()` outside `hover_lock`.
- **Marker-lost release ramp:** After `HOVER_MAX_MISSED_FRAMES` (`10` frames) without ID `0`, `release_auto_hold()` ramps Roll, Pitch, and Yaw back to neutral+trim over `RELEASE_RAMP_STEPS` (`5 × 0.03 s`) while VL53L1X holds height.
- **ToF-stale auto-land:** In `telemetry_loop`, if `airborne_state["airborne"]` is `True` and `tof_age is None` or `tof_age > TOF_MAX_AGE_SEC` (`1.3 s`), it logs a warning and triggers `trigger_auto_land()` (one-shot per stale event).
- **RC neutralize on takeoff/land/disarm:** `neutralize_rc_axes()` resets Roll, Pitch, and Yaw to `RC_NEUTRAL + TRIM` before `arm` in `takeoff_sequence`, on `Z` disarm, in `web_app.py`'s `"disarm"` command, and in shutdown cleanup; `fast_land_sequence` also resets them before `land()`.
- **Emergency disarm:** `Z` key in `main.py` or **E-STOP DISARM (Z)** in the Web UI immediately clears airborne/hover flags, neutralizes axes, and calls `disarm`.
- **Landing wait on shutdown:** Both `main.py`'s `finally` block and `web_app.py`'s `_cleanup()` wait up to `6.0 s` (or remaining time within `6.0 s` of `_last_land_time`) when airborne, `tof_cm > 10.0`, or recently landed—breaking early once a fresh ToF reading is `< 10.0 cm`—before disarming and disconnecting.
- **Signal / `atexit` cleanup (`web_app.py`):** `_cleanup()` is registered with `atexit` and `SIGINT`/`SIGTERM` (ignoring repeated signals and running Flask with `use_reloader=False`).

---

## 9. Logs and Outputs

- **Log file:** `land_aruco_hover/flight_logs/flight_YYYYMMDD_HHMMSS.log`
- **Annotated flight video:** `land_aruco_hover/flight_logs/flight_YYYYMMDD_HHMMSS.mp4` (`mp4v`, `20.0 fps`, stamped with timestamp, `AIR`/`GND`, `tof`, and `x`/`y` error)
- **Captured photos:** `land_aruco_hover/captures/photo_YYYYMMDD_HHMMSS.jpg`

### Log Categories
- `[CONFIG]` — Startup settings (source, device, target height, trims, invert flags)
- `[STARTUP]` / `[WEB]` — Session start, video thread, and drone connection events
- `[LASERS]` — Downward VL53L1X state transitions (`DOWN=... ALTINIT=...`)
- `[TELEM]` — 1 Hz telemetry (`baro`, `tof` + age, `laser`, `target`, `connected`)
- `[ALT]` — MSP 227 target height updates
- `[CMD]` — Takeoff, land, and emergency disarm commands
- `[VIS]` — Marker ID `0` acquired / lost events
- `[CTRL]` — ~5 Hz hover loop output (`x_err`, `y_err`, `yaw`, `R/P/Y` applied, `ok`, `tof`, `air`)
- `[TUNING]` / `[PHOTO]` — Live tuning updates and saved photos
- `[WARN]` / `[FATAL]` — Stale ToF, video stalls/errors, Wi-Fi glitches, or connection loss

---

## 10. Pre-Flight Checklist

- [ ] **Props-off check first:** Connect over Wi-Fi and verify telemetry and controls before fitting/spinning props.
- [ ] **Camera feed:** Confirm live downward video is active (check `--usb-device` index in the Web UI dropdown if using USB).
- [ ] **Marker detected:** Hold the drone over `DICT_4X4_50` ID `0` and confirm the detection box and center vector appear.
- [ ] **ToF reading & `ALTINIT=YES`:** Verify the **Sensors** tab (or `[LASERS]` log) shows `DOWN=OK` and `ALTINIT=YES`, and `tof` tracks height when lifted by hand.
- [ ] **Battery & clear area:** Confirm battery is charged, props/wires are clear of the VL53L1X cone, and the floor area around the tag is clear.
- [ ] **Kill switch ready:** Keep finger ready on **`Z`** (keyboard) or **E-STOP DISARM (Z)** (Web UI).

---

## 11. Known Limitations

- **Gains do not scale with height:** Pixel error (`x_err`, `y_err`) maps directly to Roll/Pitch PWM regardless of altitude, so the same pixel offset corresponds to a larger physical distance at higher altitudes.
- **No camera tilt compensation:** Pitch and roll tilt shifts the apparent marker position in the downward image without tilt compensation.
- **Closing the terminal window skips cleanup:** Force-closing the Windows terminal window kills the process without running `finally`, `SIGINT`, or `atexit` cleanup (no auto-land/disarm or `.mp4` trailer finalization).
- **`MARKER_SIZE_MM` unused:** `MARKER_SIZE_MM = 100.0` is defined in `config.py` but not used in any calculation.
- **`_video_writer_loop` thread:** Started inside `vision.detection_loop()` rather than directly in `main()`.
