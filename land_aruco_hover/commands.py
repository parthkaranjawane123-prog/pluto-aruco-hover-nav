"""
Drone RC/MSP command helpers, command worker, and target-altitude helpers.
"""

import os
import queue
import threading
import time

import cv2
import numpy as np

import config
import state
from logger import PHOTO_DIR, log_event


def get_target_altitude() -> int:
    with state.target_alt_lock:
        return config.TARGET_ALTITUDE_CM


def set_target_altitude(pluto, val_cm: int) -> None:
    with state.target_alt_lock:
        config.TARGET_ALTITUDE_CM = max(
            config.MIN_TARGET_ALTITUDE_CM,
            min(config.MAX_TARGET_ALTITUDE_CM, int(val_cm)),
        )
        new_val = config.TARGET_ALTITUDE_CM
    try:
        pluto.send_target_height_cm(new_val)
    except Exception as exc:
        log_event("WARN", f"set_height({new_val}) failed: {exc}")
    log_event("ALT", f"Target height set to {new_val} cm (MSP 227)")


def adjust_target_altitude(pluto, delta_cm: int) -> None:
    set_target_altitude(pluto, get_target_altitude() + delta_cm)


def safe_drone_call(pluto, method_name):
    try:
        getattr(pluto, method_name)()
    except Exception as exc:
        log_event("WARN", f"{method_name} failed: {type(exc).__name__}: {exc}")


def set_rc_axis(pluto, axis_attr, value):
    try:
        with pluto._lock:
            setattr(pluto, axis_attr, int(np.clip(value, config.RC_MIN, config.RC_MAX)))
    except Exception as exc:
        log_event("WARN", f"{axis_attr} write failed: {exc}")


def neutralize_rc_axes(pluto):
    set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM)
    set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM)
    set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)


def command_worker(pluto):
    while not state.stop_event.is_set():
        try:
            item = state.command_queue.get(timeout=0.1)
        except queue.Empty:
            continue

        if item == "takeoff_sequence":
            with state.waypoint_lock:
                state.waypoint_state["idx"] = 0
                state.waypoint_state["dwell_sec"] = 0.0
                state.waypoint_state["last_t"] = 0.0
                state.waypoint_state["overtime"] = False
                state.waypoint_state["waiting_id"] = None
                state.waypoint_state["search_dir"] = None
                state.waypoint_state["search_start_t"] = 0.0
                state.waypoint_state["loops_done"] = 0
            log_event("CMD", "Arming & Taking off with ws28py VL53L1X alt-hold...")
            set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.TAKEOFF_ROLL_TRIM)
            set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.TAKEOFF_PITCH_TRIM)
            set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
            safe_drone_call(pluto, "arm")
            time.sleep(0.15)
            safe_drone_call(pluto, "take_off")
            # take_off() calls box_arm(), which sets rcThrottle = 1800!
            # Reset rcThrottle back to 1500 (neutral) and keep gentle takeoff trims until airborne > 40cm.
            set_rc_axis(pluto, "rcThrottle", config.RC_NEUTRAL)
            set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.TAKEOFF_ROLL_TRIM)
            set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.TAKEOFF_PITCH_TRIM)
            deadline = time.time() + 4.5
            while time.time() < deadline and not state.stop_event.is_set():
                tof_now = pluto.get_tof_cm()
                if tof_now is not None and tof_now >= 40.0:
                    break
                time.sleep(0.1)
            neutralize_rc_axes(pluto)
            set_rc_axis(pluto, "rcThrottle", config.RC_NEUTRAL)
            set_target_altitude(pluto, get_target_altitude())
        elif item == "fast_land_sequence":
            log_event("CMD", "Landing (precision tracking active until <18cm)...")
            safe_drone_call(pluto, "land")
        elif item == "forward":
            set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM + 50)
        elif item == "backward":
            set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM - 50)
        elif item == "left":
            set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM - config.MANUAL_ROLL_PULSE_ADJUST)
        elif item == "right":
            set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM + config.MANUAL_ROLL_PULSE_ADJUST)
        elif isinstance(item, tuple) and item[0] == "neutral_axis":
            axis = item[1]
            if axis == "pitch":
                set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM)
            elif axis == "roll":
                set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM)
            elif axis == "yaw":
                set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
        else:
            safe_drone_call(pluto, item)
        state.command_queue.task_done()


AXIS_KEY_MAP = {
    "forward": "pitch", "backward": "pitch",
    "left": "roll", "right": "roll",
    "left_yaw": "yaw", "right_yaw": "yaw",
}


def pulse_command(method_name, duration=None, suspend_auto=True):
    if duration is None:
        duration = config.PULSE_DURATION
    axis = AXIS_KEY_MAP.get(method_name)
    if suspend_auto and axis in state.auto_override_until:
        with state.auto_override_lock:
            state.auto_override_until[axis] = time.time() + duration
    state.command_queue.put(method_name)
    if axis:
        with state._pulse_lock:
            old = state._pulse_timers.get(axis)
            if old is not None:
                old.cancel()
            t = threading.Timer(duration, lambda: state.command_queue.put(("neutral_axis", axis)))
            t.daemon = True
            t.start()
            state._pulse_timers[axis] = t


def clear_command_queue():
    while True:
        try:
            state.command_queue.get_nowait()
            state.command_queue.task_done()
        except queue.Empty:
            break


def trigger_auto_takeoff():
    with state.airborne_lock:
        if state.airborne_state["airborne"]:
            return False
        state.airborne_state["airborne"] = True
        state.landing_state["landing"] = False
    clear_command_queue()
    state._last_takeoff_time["t"] = time.time()
    state.command_queue.put("takeoff_sequence")
    return True


def trigger_auto_land():
    with state.airborne_lock:
        state.airborne_state["airborne"] = False
        state.landing_state["landing"] = True
    state._last_land_time["t"] = time.time()
    clear_command_queue()
    state.command_queue.put("fast_land_sequence")
    return True


def capture_photo(frame):
    fname = os.path.join(PHOTO_DIR, f"photo_{time.strftime('%Y%m%d_%H%M%S')}.jpg")
    cv2.imwrite(fname, frame)
    log_event("PHOTO", f"Saved {fname}")
