"""
Configuration constants, tunable parameters, and live tuning updater.
"""

import json
import os

import cv2

# ---------------- Firmware Telemetry (ws28py PlutoPilot.cpp) ----------------
TELEMETRY_PRINT_INTERVAL = 1.0
TOF_MAX_AGE_SEC = 1.3
RAW_DEBUG_DUMP = False
CTRL_LOG_INTERVAL_SEC = 0.20
FRAME_STALE_SEC = 1.0
# ------------------------------------------------------------------------------

# ---------------- Video Source CONFIG -----------------------------------------
VIDEO_SOURCE = "usb"   # "usb" (192.168.4.1) or "pluto" (192.168.0.1)
USB_DEVICE = "0"
USB_WIDTH = 640
USB_HEIGHT = 480
USB_FPS = 30
DISPLAY_WIDTH = 720
# ------------------------------------------------------------------------------

# ---------------- ArUco CONFIG ------------------------------------------------
DICT_NAME = cv2.aruco.DICT_4X4_50
MARKER_SIZE_MM = 150.0
MARKER_ACTIONS = {
    0: "auto_hold",
    1: "auto_hold",
    2: "auto_hold",
}
AUTO_ACTIONS_ENABLED = True
WAYPOINT_LOOP_ENABLED = True
WAYPOINT_IDS = [0, 1, 2]
WAYPOINT_HOLD_SEC = 5.0
WAYPOINT_STEPS = [
    {"id": 0, "sec": 5.0, "dir": "forward", "dist_cm": 100.0},
    {"id": 1, "sec": 5.0, "dir": "forward", "dist_cm": 100.0},
    {"id": 2, "sec": 5.0, "dir": "forward", "dist_cm": 100.0},
]
WAYPOINT_HOLD_SECS = {0: 5.0, 1: 5.0, 2: 5.0}
WAYPOINT_NEXT_DIRS = {0: "forward", 1: "forward", 2: "forward"}  # "wait", "forward", "backward", "left", "right"
WAYPOINT_STEP_DIST_CM = {0: 100.0, 1: 100.0, 2: 100.0}  # signed cm (+ forward/right, - reverse)
WAYPOINT_MAX_LOOPS = 0  # 0 = infinite loop; N = land after N completed loops
WAYPOINT_BOX_PX = 40.0
TRANSIT_ERR_CAP_PX = 160.0
TRANSIT_MAX_ADJUST = 38.0
NAV_SEARCH_RC = 22
NAV_SEC_PER_100CM = 2.5     # rough flight time per 100 cm at NAV_SEARCH_RC
NAV_SEARCH_TIMEOUT_SEC = 2.5
# ------------------------------------------------------------------------------

# ---------------- Altitude / Set-Height CONFIG --------------------------------
TARGET_ALTITUDE_CM = 120
MIN_TARGET_ALTITUDE_CM = 20
MAX_TARGET_ALTITUDE_CM = 180   # VL53L1X alt-hold hands over to baro above 190 cm

RC_NEUTRAL = 1500
RC_MIN = 1200
RC_MAX = 2000

# Software trim (0 by default; adjust in Tuning tab only if your frame has steady drift)
PITCH_TRIM = -6
ROLL_TRIM = 0
YAW_TRIM = 0
TAKEOFF_ROLL_TRIM = -4
TAKEOFF_PITCH_TRIM = 0
AUTOTRIM_MAX_ABS = 25
# ------------------------------------------------------------------------------

# ---------------- Downward Hover PID CONFIG -----------------------------------
# Camera orientation flags (flip if camera is mounted rotated 180 deg)
INVERT_ROLL = False
INVERT_PITCH = False
INVERT_YAW = True

ROLL_HOLD_ENABLED = True
KP_ROLL = 0.42
KI_ROLL = 0.065
KD_ROLL = 0.38
ROLL_DEADZONE_PX = 12.0
ROLL_DERIV_FILTER = 0.30
HOVER_ROLL_MAX_ADJUST = 42
INTEGRAL_ROLL_MAX = 800.0

PITCH_HOLD_ENABLED = True
KP_PITCH = 0.42
KI_PITCH = 0.08
KD_PITCH = 0.46
PITCH_DEADZONE_PX = 12.0
PITCH_DERIV_FILTER = 0.30
HOVER_PITCH_MAX_ADJUST = 42
LAND_MAX_ADJUST = 60
INTEGRAL_PITCH_MAX = 800.0

YAW_HOLD_ENABLED = True
KP_YAW = 1.55
KD_YAW = 0.22
YAW_DEADZONE_DEG = 8.0
YAW_DERIV_FILTER = 0.40
HOVER_YAW_MAX_ADJUST = 60
YAW_ALIGN_BOX_PX = 110.0
YAW_180_LATCH_ENTER_DEG = 150.0
YAW_180_LATCH_EXIT_DEG = 120.0

INTEGRAL_DECAY_WHEN_CONTAINED = 0.998
INTEGRAL_KEEP_ON_RELEASE = 0.85
INTEGRAL_KEEP_WINDOW_SEC = 5.0
MISS_DECAY = 0.7
REACQ_RAMP_SEC = 1.0
REACQ_START_FRAC = 0.65

# Stability enhancements (height scaling, IMU tilt compensation, alpha-beta filter)
HEIGHT_SCALE_ENABLED = True
HEIGHT_REF_CM = 80.0
HEIGHT_SCALE_MIN = 0.5
HEIGHT_SCALE_MAX = 1.6
TILT_COMP_ENABLED = True
TILT_COMP_PX_PER_DEG = 2.5
TILT_COMP_MAX_PX = 60.0
TILT_SIGN_ROLL = -1
TILT_SIGN_PITCH = -1
AB_FILTER_ENABLED = True
AB_ALPHA = 0.55
AB_BETA = 0.14
LATENCY_LEAD_SEC = 0.08
BRAKE_DEADZONE_VEL_PXS = 135.0
BRAKE_ZONE_PX = 75.0
BRAKE_VEL_THRESH = 80.0
BRAKE_KD_MULT = 1.4
SOFT_DEADZONE_P_FRAC = 0.25
BATT_SCALE_ENABLED = False
BATT_REF_V = 4.0
BATT_SCALE_MIN = 1.0
BATT_SCALE_MAX = 1.25

RC_SLEW_MAX_PER_SEC = 450.0
HOVER_MAX_MISSED_FRAMES = 14
RELEASE_RAMP_STEPS = 5
RELEASE_RAMP_STEP_SEC = 0.03

PULSE_DURATION = 0.2
MANUAL_ROLL_PULSE_ADJUST = 50
MANUAL_ROLL_PULSE_DURATION = 0.15
# ------------------------------------------------------------------------------


def apply_tuning_config(cfg):
    global KP_ROLL, KI_ROLL, KD_ROLL, ROLL_DEADZONE_PX
    global KP_PITCH, KI_PITCH, KD_PITCH, PITCH_DEADZONE_PX
    global KP_YAW, KD_YAW, YAW_DEADZONE_DEG
    global ROLL_TRIM, PITCH_TRIM, YAW_TRIM, TAKEOFF_ROLL_TRIM, TAKEOFF_PITCH_TRIM
    global INVERT_ROLL, INVERT_PITCH, ROLL_HOLD_ENABLED, PITCH_HOLD_ENABLED, YAW_HOLD_ENABLED, AUTO_ACTIONS_ENABLED
    if "kp_roll" in cfg: KP_ROLL = float(cfg["kp_roll"])
    if "ki_roll" in cfg: KI_ROLL = float(cfg["ki_roll"])
    if "kd_roll" in cfg: KD_ROLL = float(cfg["kd_roll"])
    if "roll_deadzone" in cfg: ROLL_DEADZONE_PX = float(cfg["roll_deadzone"])
    if "kp_pitch" in cfg: KP_PITCH = float(cfg["kp_pitch"])
    if "ki_pitch" in cfg: KI_PITCH = float(cfg["ki_pitch"])
    if "kd_pitch" in cfg: KD_PITCH = float(cfg["kd_pitch"])
    if "pitch_deadzone" in cfg: PITCH_DEADZONE_PX = float(cfg["pitch_deadzone"])
    if "kp_yaw" in cfg: KP_YAW = float(cfg["kp_yaw"])
    if "kd_yaw" in cfg: KD_YAW = float(cfg["kd_yaw"])
    if "yaw_deadzone" in cfg: YAW_DEADZONE_DEG = float(cfg["yaw_deadzone"])
    if "roll_trim" in cfg: ROLL_TRIM = int(cfg["roll_trim"])
    if "pitch_trim" in cfg: PITCH_TRIM = int(cfg["pitch_trim"])
    if "yaw_trim" in cfg: YAW_TRIM = int(cfg["yaw_trim"])
    if "takeoff_roll_trim" in cfg: TAKEOFF_ROLL_TRIM = int(cfg["takeoff_roll_trim"])
    if "takeoff_pitch_trim" in cfg: TAKEOFF_PITCH_TRIM = int(cfg["takeoff_pitch_trim"])
    if "invert_roll" in cfg: INVERT_ROLL = bool(cfg["invert_roll"])
    if "invert_pitch" in cfg: INVERT_PITCH = bool(cfg["invert_pitch"])
    if "roll_hold_enabled" in cfg: ROLL_HOLD_ENABLED = bool(cfg["roll_hold_enabled"])
    if "pitch_hold_enabled" in cfg: PITCH_HOLD_ENABLED = bool(cfg["pitch_hold_enabled"])
    if "yaw_hold_enabled" in cfg: YAW_HOLD_ENABLED = bool(cfg["yaw_hold_enabled"])
    if "auto_actions_enabled" in cfg: AUTO_ACTIONS_ENABLED = bool(cfg["auto_actions_enabled"])


def set_waypoint_config(items, enabled=True, max_loops=None):
    """Update step-indexed 4x4 waypoint route (duplicate tag IDs allowed), max loops, and MARKER_ACTIONS."""
    global WAYPOINT_LOOP_ENABLED, WAYPOINT_STEPS, WAYPOINT_IDS, WAYPOINT_HOLD_SECS, WAYPOINT_NEXT_DIRS, WAYPOINT_STEP_DIST_CM, WAYPOINT_MAX_LOOPS, MARKER_ACTIONS
    valid_dirs = (
        "wait", "forward", "backward", "left", "right",
        "land", "photo", "set_height",
        "yaw_left", "yaw_right", "yaw_180", "yaw_custom",
    )
    clean_steps = []
    clean_ids = []
    clean_secs = {}
    clean_dirs = {}
    clean_dists = {}
    for item in items:
        mid = int(item["id"])
        sec = max(1.0, float(item.get("sec", WAYPOINT_HOLD_SEC)))
        d = str(item.get("dir", "forward")).lower()
        if d not in valid_dirs:
            d = "wait"
        dist_cm = float(item.get("dist_cm", 100.0))
        if 0 <= mid <= 49:
            clean_steps.append({"id": mid, "sec": sec, "dir": d, "dist_cm": dist_cm})
            clean_ids.append(mid)
            clean_secs[mid] = sec
            clean_dirs[mid] = d
            clean_dists[mid] = dist_cm
    if not clean_steps:
        raise ValueError("At least one valid 4x4 tag (ID 0-49) is required")
    WAYPOINT_STEPS = clean_steps
    WAYPOINT_IDS = clean_ids
    WAYPOINT_HOLD_SECS = clean_secs
    WAYPOINT_NEXT_DIRS = clean_dirs
    WAYPOINT_STEP_DIST_CM = clean_dists
    MARKER_ACTIONS = {mid: "auto_hold" for mid in set(clean_ids)}
    WAYPOINT_LOOP_ENABLED = bool(enabled)
    if max_loops is not None:
        WAYPOINT_MAX_LOOPS = max(0, int(max_loops))


_TRIM_STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "trim_state.json")
if os.path.exists(_TRIM_STATE_PATH):
    try:
        with open(_TRIM_STATE_PATH, "r", encoding="utf-8") as _f:
            _trim_data = json.load(_f)
        if "roll_trim" in _trim_data:
            ROLL_TRIM = max(-AUTOTRIM_MAX_ABS, min(AUTOTRIM_MAX_ABS, int(_trim_data["roll_trim"])))
        if "pitch_trim" in _trim_data:
            PITCH_TRIM = max(-AUTOTRIM_MAX_ABS, min(AUTOTRIM_MAX_ABS, int(_trim_data["pitch_trim"])))
    except Exception:
        pass
