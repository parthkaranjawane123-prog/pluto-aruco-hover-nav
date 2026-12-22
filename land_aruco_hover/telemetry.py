"""
Telemetry polling loop, ToF staleness safety guard, and snapshot builder.
"""

import time

import config
import state
from commands import get_target_altitude, trigger_auto_land
from logger import _log_filename, log_event


def imu_loop(pluto):
    while not state.stop_event.is_set():
        if getattr(pluto, "connected", False):
            try:
                if hasattr(pluto, "drain_debug"):
                    pluto.drain_debug()
                att_r, att_p, att_t = pluto.get_attitude()
                if att_t is not None:
                    with state._imu_lock:
                        state._imu_att["roll"] = att_r
                        state._imu_att["pitch"] = att_p
                        state._imu_att["t"] = att_t
            except Exception:
                pass
        time.sleep(0.025)


def telemetry_loop(pluto):
    consecutive_failures = 0
    tof_stale_triggered = False
    while not state.stop_event.is_set():
        if not getattr(pluto, "connected", False):
            consecutive_failures = 0
            tof_stale_triggered = False
            time.sleep(0.5)
            continue
        try:
            rx_lock = getattr(pluto, "_rx_lock", None)
            if rx_lock is not None:
                with rx_lock:
                    altitude = pluto.get_height()
            else:
                altitude = pluto.get_height()
            tof_cm = pluto.get_tof_cm()
            tof_age = pluto.get_tof_age()
            down_state, alt_init_ok = pluto.get_laser_status()
            with state.airborne_lock:
                is_airborne = state.airborne_state["airborne"]
            since_takeoff = time.time() - state._last_takeoff_time["t"]
            if is_airborne and since_takeoff > 3.0 and (tof_age is None or tof_age > config.TOF_MAX_AGE_SEC):
                if not tof_stale_triggered:
                    log_event("WARN", f"ToF stale while airborne (age={tof_age}) -- triggering auto land")
                    trigger_auto_land()
                    tof_stale_triggered = True
            else:
                tof_stale_triggered = False
            with state._telemetry_lock:
                state._telemetry_snapshot["baro_alt_cm"] = altitude
                state._telemetry_snapshot["tof_cm"] = tof_cm
                state._telemetry_snapshot["tof_age_s"] = round(tof_age, 2) if tof_age is not None else None
                state._telemetry_snapshot["laser_down"] = down_state
                state._telemetry_snapshot["alt_init_ok"] = alt_init_ok
            consecutive_failures = 0
            tof_str = f"{tof_cm:.1f}cm(age={tof_age:.2f}s)" if tof_cm is not None and tof_age is not None else "none"
            laser_str = f"{down_state}/ALTINIT={'YES' if alt_init_ok else 'NO'}" if down_state else "unknown"
            log_event("TELEM", f"baro={altitude}cm tof={tof_str} laser={laser_str} target={get_target_altitude()}cm connected={getattr(pluto, 'connected', False)}")
        except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError, OSError) as exc:
            consecutive_failures += 1
            log_event("WARN", f"Wi-Fi glitch #{consecutive_failures}/3 ({type(exc).__name__})")
            if consecutive_failures >= 3:
                log_event("WARN", "Connection lost -- marked DISCONNECTED (ready to reconnect)")
                pluto.connected = False
                try:
                    pluto.disconnect()
                except Exception:
                    pass
                with state.airborne_lock:
                    state.airborne_state["airborne"] = False
                    state.landing_state["landing"] = False
                with state.hover_lock:
                    state.hover_state["active"] = False
                consecutive_failures = 0
            time.sleep(1.0)
            continue
        except Exception as exc:
            log_event("WARN", f"Telemetry error: {exc}")
        time.sleep(config.TELEMETRY_PRINT_INTERVAL)


def get_telemetry_snapshot(pluto=None):
    with state._telemetry_lock:
        snap = dict(state._telemetry_snapshot)
    if pluto is not None:
        tof_age = pluto.get_tof_age()
        snap["tof_cm"] = pluto.get_tof_cm()
        snap["tof_age_s"] = round(tof_age, 2) if tof_age is not None else None
        down_state, alt_init_ok = pluto.get_laser_status()
        snap["laser_down"] = down_state
        snap["alt_init_ok"] = alt_init_ok
        snap["connected"] = bool(getattr(pluto, "connected", False))
    else:
        snap["connected"] = False
    with state.airborne_lock:
        snap["airborne"] = state.airborne_state["airborne"]
    with state.hover_lock:
        snap["hover_active"] = state.hover_state["active"]
    snap["target_altitude_cm"] = get_target_altitude()
    snap["auto_actions_enabled"] = config.AUTO_ACTIONS_ENABLED
    snap["log_file"] = _log_filename
    with state.waypoint_lock:
        wp_idx = state.waypoint_state["idx"]
        wp_dwell = round(state.waypoint_state["dwell_sec"], 1)
        wp_overtime = state.waypoint_state["overtime"]
        wp_waiting = state.waypoint_state["waiting_id"]
        wp_sdir = state.waypoint_state["search_dir"]
        wp_sstart = state.waypoint_state["search_start_t"]
        wp_loops = state.waypoint_state["loops_done"]
    wp_steps = list(config.WAYPOINT_STEPS)
    cur_step = wp_steps[wp_idx % len(wp_steps)] if (config.WAYPOINT_LOOP_ENABLED and wp_steps) else None
    cur_id = cur_step["id"] if cur_step is not None else None
    cur_hold = float(cur_step["sec"]) if cur_step is not None else config.WAYPOINT_HOLD_SEC
    snap["waypoint"] = {
        "enabled": config.WAYPOINT_LOOP_ENABLED,
        "items": [dict(s) for s in wp_steps],
        "current_id": cur_id,
        "current_step": (wp_idx % len(wp_steps)) + 1 if wp_steps else 0,
        "total_steps": len(wp_steps),
        "dwell_sec": wp_dwell,
        "hold_sec": cur_hold,
        "overtime": wp_overtime,
        "waiting_id": wp_waiting,
        "search_dir": wp_sdir,
        "search_elapsed": round(max(0.0, time.time() - wp_sstart), 1) if wp_sdir else 0.0,
        "search_timeout": round(float(state.waypoint_state.get("search_timeout_sec", config.NAV_SEARCH_TIMEOUT_SEC)), 1),
        "loops_done": wp_loops,
        "max_loops": config.WAYPOINT_MAX_LOOPS,
    }
    snap["tuning"] = {
        "kp_roll": config.KP_ROLL, "ki_roll": config.KI_ROLL, "kd_roll": config.KD_ROLL, "roll_deadzone": config.ROLL_DEADZONE_PX,
        "kp_pitch": config.KP_PITCH, "ki_pitch": config.KI_PITCH, "kd_pitch": config.KD_PITCH, "pitch_deadzone": config.PITCH_DEADZONE_PX,
        "kp_yaw": config.KP_YAW, "kd_yaw": config.KD_YAW, "yaw_deadzone": config.YAW_DEADZONE_DEG,
        "roll_trim": config.ROLL_TRIM, "pitch_trim": config.PITCH_TRIM, "yaw_trim": config.YAW_TRIM,
        "takeoff_roll_trim": config.TAKEOFF_ROLL_TRIM, "takeoff_pitch_trim": config.TAKEOFF_PITCH_TRIM,
        "invert_roll": config.INVERT_ROLL, "invert_pitch": config.INVERT_PITCH,
        "roll_hold_enabled": config.ROLL_HOLD_ENABLED, "pitch_hold_enabled": config.PITCH_HOLD_ENABLED,
        "yaw_hold_enabled": config.YAW_HOLD_ENABLED,
    }
    with state._recent_logs_lock:
        snap["logs"] = list(state._recent_logs[-60:])
    return snap
