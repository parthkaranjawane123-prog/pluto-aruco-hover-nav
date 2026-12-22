"""
Shared runtime state (locks, events, queues, and snapshots).
Imports nothing from the project.
"""

import queue
import threading

stop_event = threading.Event()
video_stop_event = threading.Event()

latest_frame = None
frame_lock = threading.Lock()
_last_frame_time = {"t": 0.0}
_frame_version = {"v": 0}
_stale_frame_warned = {"warned": False}

latest_display_frame = None
display_lock = threading.Lock()

command_queue = queue.Queue()
_pulse_timers = {}
_pulse_lock = threading.Lock()

airborne_lock = threading.Lock()
airborne_state = {"airborne": False}
landing_state = {"landing": False}
_last_land_time = {"t": 0.0}
_last_takeoff_time = {"t": 0.0}

hover_lock = threading.Lock()
hover_state = {"active": False, "missed": 0}
waypoint_lock = threading.Lock()
waypoint_state = {
    "idx": 0,
    "dwell_sec": 0.0,
    "last_t": 0.0,
    "overtime": False,
    "waiting_id": None,
    "search_dir": None,
    "search_start_t": 0.0,
    "loops_done": 0,
}
_tag_was_seen = {0: False, 1: False, 2: False}
_reacquire_time = {"t": 0.0}
_release_time = {"t": 0.0}
_last_lat_log_t = {"t": 0.0}
_imu_lock = threading.Lock()
_imu_att = {"roll": 0.0, "pitch": 0.0, "t": 0.0}
_tilt_stale_warned = {"warned": False}

auto_override_lock = threading.Lock()
auto_override_until = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}

target_alt_lock = threading.Lock()

_last_ctrl_log_t = {"t": 0.0}

_telemetry_lock = threading.Lock()
_telemetry_snapshot = {
    "baro_alt_cm": None,
    "tof_cm": None,
    "tof_age_s": None,
    "laser_down": None,
    "alt_init_ok": None,
    "marker_seen": False,
    "x_err_px": 0.0,
    "y_err_px": 0.0,
    "yaw_deg": 0.0,
    "applied_roll": 0.0,
    "applied_pitch": 0.0,
    "applied_yaw": 0.0,
    "all_ok": False,
}

_recent_logs = []
_recent_logs_lock = threading.Lock()

_video_queue = queue.Queue(maxsize=2)

ARROW_LEFT = (65361, 2424832)
ARROW_RIGHT = (65363, 2555904)
ARROW_UP = (65362, 2490368)
ARROW_DOWN = (65364, 2621440)
