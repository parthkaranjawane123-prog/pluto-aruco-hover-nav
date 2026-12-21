"""
ArUco detection, visual annotation, and detection/control loop.
"""

import queue
import threading
import time

import cv2
import numpy as np

import config
import pid
import state
from commands import capture_photo, set_rc_axis, trigger_auto_land, trigger_auto_takeoff
from logger import _video_writer_loop, log_event


def create_aruco_detector():
    aruco_dict = cv2.aruco.getPredefinedDictionary(config.DICT_NAME)
    aruco_params = cv2.aruco.DetectorParameters()
    aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    aruco_params.adaptiveThreshWinSizeMin = 5
    aruco_params.adaptiveThreshWinSizeMax = 45
    aruco_params.adaptiveThreshWinSizeStep = 4
    aruco_params.adaptiveThreshConstant = 4
    aruco_params.polygonalApproxAccuracyRate = 0.07
    aruco_params.minMarkerPerimeterRate = 0.04
    aruco_params.maxMarkerPerimeterRate = 4.0
    aruco_params.minOtsuStdDev = 2.5
    aruco_params.perspectiveRemovePixelPerCell = 10
    aruco_params.perspectiveRemoveIgnoredMarginPerCell = 0.20
    aruco_params.errorCorrectionRate = 0.5
    return cv2.aruco.ArucoDetector(aruco_dict, aruco_params)


def detect_and_annotate(frame, detector, pluto):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        # Unsharp-mask fallback for motion-blurred / low-contrast analog FPV frames
        sharp = cv2.addWeighted(gray, 1.5, cv2.GaussianBlur(gray, (5, 5), 0), -0.5, 0)
        corners, ids, _ = detector.detectMarkers(sharp)
    clean_frame = frame.copy()

    detected_ids = set()
    hold_corners = None
    frame_h, frame_w = frame.shape[:2]
    cx_int, cy_int = frame_w // 2, frame_h // 2

    if ids is not None:
        for i, raw_id in enumerate(ids.flatten()):
            marker_id = int(raw_id)
            if marker_id not in config.MARKER_ACTIONS:
                continue
            cv2.aruco.drawDetectedMarkers(frame, [corners[i]], np.array([[marker_id]]))
            detected_ids.add(marker_id)
            action = config.MARKER_ACTIONS[marker_id]
            if action == "auto_hold":
                hold_corners = corners[i]

            if config.AUTO_ACTIONS_ENABLED and not state._tag_was_seen.get(marker_id, False):
                if action == "takeoff":
                    trigger_auto_takeoff()
                elif action == "land":
                    trigger_auto_land()
                elif action == "photo":
                    capture_photo(clean_frame)
                elif action == "auto_hold":
                    with state.hover_lock:
                        was_already_active = state.hover_state["active"]
                    if not was_already_active:
                        keep_int = (state._release_time["t"] > 0.0 and (time.time() - state._release_time["t"]) < config.INTEGRAL_KEEP_WINDOW_SEC)
                        pid._reset_pid_state(keep_integral=keep_int)
                        state._reacquire_time["t"] = time.time()
                        log_event("VIS", f"Marker ID {marker_id} acquired -- downward hover active")

    cv2.drawMarker(frame, (cx_int, cy_int), (255, 255, 0), cv2.MARKER_CROSS, 20, 2)

    if config.AUTO_ACTIONS_ENABLED:
        with state.airborne_lock:
            is_airborne = state.airborne_state["airborne"]
            is_landing = state.landing_state["landing"]

        if is_landing:
            tof_land = pluto.get_tof_cm()
            tof_land_age = pluto.get_tof_age()
            land_age = time.time() - state._last_land_time["t"]
            on_floor = (tof_land is not None and tof_land_age is not None and tof_land_age < config.TOF_MAX_AGE_SEC and tof_land < 18.0)
            if on_floor or land_age > 4.0:
                with state.airborne_lock:
                    state.landing_state["landing"] = False
                is_landing = False
                pid.release_auto_hold(pluto)

        track_active = is_airborne or is_landing

        if hold_corners is not None:
            with state.hover_lock:
                state.hover_state["active"] = True
                state.hover_state["missed"] = 0

            c = hold_corners[0]
            mc_x = float(c[:, 0].mean())
            mc_y = float(c[:, 1].mean())

            raw_x_err = (frame_w / 2.0) - mc_x
            # Top of image = drone front: marker above center (mc_y < cy) -> positive pitch (forward)
            raw_y_err = mc_y - (frame_h / 2.0)
            if config.INVERT_ROLL:
                raw_x_err = -raw_x_err
            if config.INVERT_PITCH:
                raw_y_err = -raw_y_err

            tx, ty = 0.0, 0.0
            if config.TILT_COMP_ENABLED:
                with state._imu_lock:
                    r_deg = state._imu_att["roll"]
                    p_deg = state._imu_att["pitch"]
                    imu_t = state._imu_att["t"]
                if imu_t <= 0.0 or (time.time() - imu_t) > 0.2:
                    if not state._tilt_stale_warned["warned"]:
                        log_event("WARN", "IMU tilt stale (>0.2s) -- tilt compensation zeroed")
                        state._tilt_stale_warned["warned"] = True
                else:
                    state._tilt_stale_warned["warned"] = False
                    tx = max(-config.TILT_COMP_MAX_PX, min(config.TILT_COMP_MAX_PX, r_deg * config.TILT_COMP_PX_PER_DEG * config.TILT_SIGN_ROLL))
                    ty = max(-config.TILT_COMP_MAX_PX, min(config.TILT_COMP_MAX_PX, p_deg * config.TILT_COMP_PX_PER_DEG * config.TILT_SIGN_PITCH))
                    raw_x_err -= tx
                    raw_y_err -= ty

            if config.HEIGHT_SCALE_ENABLED:
                tof_now = pluto.get_tof_cm()
                tof_age_now = pluto.get_tof_age()
                if tof_now is not None and tof_age_now is not None and tof_age_now < config.TOF_MAX_AGE_SEC and tof_now > 10.0:
                    h_scale = max(config.HEIGHT_SCALE_MIN, min(config.HEIGHT_SCALE_MAX, tof_now / config.HEIGHT_REF_CM))
                    raw_x_err *= h_scale
                    raw_y_err *= h_scale

            if track_active:
                ok_x, app_r = pid.run_axis_pid(
                    pluto, "roll", "rcRoll", config.ROLL_TRIM, raw_x_err,
                    config.ROLL_DEADZONE_PX, config.KP_ROLL, config.KI_ROLL, config.KD_ROLL,
                    config.ROLL_DERIV_FILTER, config.INTEGRAL_ROLL_MAX, config.HOVER_ROLL_MAX_ADJUST,
                ) if config.ROLL_HOLD_ENABLED else (True, 0.0)

                ok_y, app_p = pid.run_axis_pid(
                    pluto, "pitch", "rcPitch", config.PITCH_TRIM, raw_y_err,
                    config.PITCH_DEADZONE_PX, config.KP_PITCH, config.KI_PITCH, config.KD_PITCH,
                    config.PITCH_DERIV_FILTER, config.INTEGRAL_PITCH_MAX, config.HOVER_PITCH_MAX_ADJUST,
                ) if config.PITCH_HOLD_ENABLED else (True, 0.0)

                ok_yaw, yaw_deg = pid.run_yaw_hold(pluto, hold_corners) if config.YAW_HOLD_ENABLED else (True, 0.0)
            else:
                pid._reset_pid_state()
                ok_x = abs(raw_x_err) <= config.ROLL_DEADZONE_PX
                ok_y = abs(raw_y_err) <= config.PITCH_DEADZONE_PX
                ok_yaw = True
                app_r, app_p, yaw_deg = 0.0, 0.0, 0.0

            all_ok = ok_x and ok_y and ok_yaw
            with state._telemetry_lock:
                state._telemetry_snapshot["marker_seen"] = True
                state._telemetry_snapshot["x_err_px"] = round(raw_x_err, 1)
                state._telemetry_snapshot["y_err_px"] = round(raw_y_err, 1)
                state._telemetry_snapshot["yaw_deg"] = round(yaw_deg, 1)
                state._telemetry_snapshot["applied_roll"] = round(app_r, 1)
                state._telemetry_snapshot["applied_pitch"] = round(app_p, 1)
                state._telemetry_snapshot["applied_yaw"] = round(pid._prev_applied["yaw"], 1)
                state._telemetry_snapshot["all_ok"] = all_ok
            color = (0, 255, 0) if (track_active and all_ok) else ((0, 0, 255) if track_active else (0, 255, 255))
            cv2.line(frame, (cx_int, cy_int), (int(mc_x), int(mc_y)), color, 2)
            cv2.circle(frame, (int(mc_x), int(mc_y)), 6, color, -1)

            now_log = time.time()
            if (now_log - state._last_ctrl_log_t["t"]) >= config.CTRL_LOG_INTERVAL_SEC:
                state._last_ctrl_log_t["t"] = now_log
                tof_now = pluto.get_tof_cm()
                tof_s = f"{tof_now:.1f}" if tof_now is not None else "--"
                log_event(
                    "CTRL",
                    f"x_err={raw_x_err:+.0f}px(R={app_r:+.0f}) y_err={raw_y_err:+.0f}px(P={app_p:+.0f}) "
                    f"yaw={yaw_deg:+.1f}deg(Y={pid._prev_applied['yaw']:+.0f}) tx={tx:+.1f} ty={ty:+.1f} ok={all_ok} tof={tof_s}cm air={is_airborne}",
                )
        else:
            with state._telemetry_lock:
                state._telemetry_snapshot["marker_seen"] = False
                state._telemetry_snapshot["all_ok"] = False
            with state.hover_lock:
                was_active = state.hover_state["active"]
                if was_active:
                    state.hover_state["missed"] += 1
                    give_up = state.hover_state["missed"] > config.HOVER_MAX_MISSED_FRAMES
                else:
                    give_up = False
            if was_active and give_up:
                log_event("VIS", "Marker ID 0 lost -- neutralizing Roll/Pitch/Yaw (VL53L1X holds height)")
                pid.release_auto_hold(pluto)
            elif was_active:
                for axis, rc_attr, trim in (
                    ("roll", "rcRoll", config.ROLL_TRIM),
                    ("pitch", "rcPitch", config.PITCH_TRIM),
                    ("yaw", "rcYaw", config.YAW_TRIM),
                ):
                    pid._prev_applied[axis] *= config.MISS_DECAY
                    set_rc_axis(pluto, rc_attr, config.RC_NEUTRAL + trim + pid._prev_applied[axis])

    for marker_id in config.MARKER_ACTIONS:
        state._tag_was_seen[marker_id] = marker_id in detected_ids


def detection_loop(detector, pluto):
    threading.Thread(target=_video_writer_loop, args=(pluto,), daemon=True).start()
    last_ver = -1
    while not state.stop_event.is_set():
        last_t = state._last_frame_time["t"]
        if last_t > 0 and (time.time() - last_t > config.FRAME_STALE_SEC):
            if not state._stale_frame_warned["warned"]:
                log_event("WARN", "Video feed stalled -- releasing hover hold.")
                state._stale_frame_warned["warned"] = True
            with state.hover_lock:
                was_active = state.hover_state["active"]
            if was_active:
                pid.release_auto_hold(pluto)
            time.sleep(0.05)
            continue
        state._stale_frame_warned["warned"] = False

        with state.frame_lock:
            frame = state.latest_frame.copy() if state.latest_frame is not None else None
            ver = state._frame_version["v"]
        if frame is None or ver == last_ver:
            time.sleep(0.005)
            continue
        last_ver = ver

        frame_age_ms = (time.time() - state._last_frame_time["t"]) * 1000.0
        t0 = time.perf_counter()
        try:
            detect_and_annotate(frame, detector, pluto)
        except Exception as exc:
            log_event("WARN", f"Detection error: {exc}")
        proc_ms = (time.perf_counter() - t0) * 1000.0
        now_lat = time.time()
        if now_lat - state._last_lat_log_t["t"] >= 2.0:
            state._last_lat_log_t["t"] = now_lat
            log_event("LAT", f"frame_age={frame_age_ms:.1f}ms detect={proc_ms:.1f}ms")

        with state.display_lock:
            state.latest_display_frame = frame

        try:
            state._video_queue.put_nowait(frame.copy())
        except queue.Full:
            pass
