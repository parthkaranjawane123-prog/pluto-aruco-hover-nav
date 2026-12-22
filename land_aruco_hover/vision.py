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
from commands import capture_photo, set_rc_axis, set_target_altitude, trigger_auto_land, trigger_auto_takeoff
from logger import _video_writer_loop, log_event


_GAMMA_LUT = np.array([min(255, int((i / 255.0) ** 1.6 * 255.0)) for i in range(256)], dtype=np.uint8)


def create_aruco_detector():
    aruco_dict = cv2.aruco.getPredefinedDictionary(config.DICT_NAME)
    aruco_params = cv2.aruco.DetectorParameters()
    aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    aruco_params.adaptiveThreshWinSizeMin = 5
    aruco_params.adaptiveThreshWinSizeMax = 45
    aruco_params.adaptiveThreshWinSizeStep = 8
    aruco_params.adaptiveThreshConstant = 6
    aruco_params.polygonalApproxAccuracyRate = 0.08
    aruco_params.minMarkerPerimeterRate = 0.03
    aruco_params.maxMarkerPerimeterRate = 4.0
    aruco_params.minOtsuStdDev = 1.0
    aruco_params.perspectiveRemovePixelPerCell = 8
    aruco_params.perspectiveRemoveIgnoredMarginPerCell = 0.20
    aruco_params.errorCorrectionRate = 0.85
    return cv2.aruco.ArucoDetector(aruco_dict, aruco_params)


def detect_and_annotate(frame, detector, pluto):
    target_wp_id = None
    next_wp_id = None
    cur_wp_step = None
    need_next_for_overtime = False
    if config.WAYPOINT_LOOP_ENABLED and config.WAYPOINT_STEPS:
        with state.waypoint_lock:
            n_wp = len(config.WAYPOINT_STEPS)
            idx_wp = state.waypoint_state["idx"] % n_wp
            cur_wp_step = config.WAYPOINT_STEPS[idx_wp]
            target_wp_id = cur_wp_step["id"]
            next_wp_id = config.WAYPOINT_STEPS[(idx_wp + 1) % n_wp]["id"]
            need_next_for_overtime = state.waypoint_state["overtime"]

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    raw_ids_set = set(int(x) for x in ids.flatten()) if ids is not None else set()
    need_fallback = (
        (ids is None)
        or (target_wp_id is not None and target_wp_id not in raw_ids_set)
        or (next_wp_id is not None and need_next_for_overtime and next_wp_id not in raw_ids_set)
    )
    if need_fallback:
        # Gamma-darkened unsharp fallback for ceiling-glare / motion-blurred analog FPV frames
        dk = cv2.LUT(gray, _GAMMA_LUT)
        sharp = cv2.addWeighted(dk, 1.5, cv2.GaussianBlur(dk, (5, 5), 0), -0.5, 0)
        c2, i2, _ = detector.detectMarkers(sharp)
        if i2 is not None:
            if ids is None:
                corners, ids = c2, i2
            else:
                # Merge any newly discovered markers from pass 2 without losing pass 1 detections
                merged_c = list(corners)
                merged_i = list(ids.flatten())
                for ci, ri in zip(c2, i2.flatten()):
                    if int(ri) not in raw_ids_set:
                        merged_c.append(ci)
                        merged_i.append(int(ri))
                        raw_ids_set.add(int(ri))
                corners = tuple(merged_c)
                ids = np.array(merged_i, dtype=ids.dtype).reshape(-1, 1)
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
                if target_wp_id is None or marker_id == target_wp_id:
                    hold_corners = corners[i]

            if config.AUTO_ACTIONS_ENABLED and not state._tag_was_seen.get(marker_id, False):
                if action == "takeoff":
                    trigger_auto_takeoff()
                elif action == "land":
                    trigger_auto_land()
                elif action == "photo":
                    capture_photo(clean_frame)
                elif action == "auto_hold" and (target_wp_id is None or marker_id == target_wp_id):
                    with state.hover_lock:
                        was_already_active = state.hover_state["active"]
                    if not was_already_active:
                        keep_int = (state._release_time["t"] > 0.0 and (time.time() - state._release_time["t"]) < config.INTEGRAL_KEEP_WINDOW_SEC)
                        pid._reset_pid_state(keep_integral=keep_int)
                        state._reacquire_time["t"] = time.time()
                        log_event("VIS", f"Marker ID {marker_id} acquired -- downward hover active")

    cv2.drawMarker(frame, (cx_int, cy_int), (255, 255, 0), cv2.MARKER_CROSS, 20, 2)
    if target_wp_id is not None:
        b = int(config.WAYPOINT_BOX_PX)
        cv2.rectangle(frame, (cx_int - b, cy_int - b), (cx_int + b, cy_int + b), (0, 200, 100), 1)

    if config.AUTO_ACTIONS_ENABLED:
        with state.airborne_lock:
            is_airborne = state.airborne_state["airborne"]
            is_landing = state.landing_state["landing"]

        if is_landing:
            tof_land = pluto.get_tof_cm()
            tof_land_age = pluto.get_tof_age()
            land_age = time.time() - state._last_land_time["t"]
            on_floor = (tof_land is not None and tof_land_age is not None and tof_land_age < config.TOF_MAX_AGE_SEC and tof_land < 22.0)
            if on_floor or land_age > 12.0:
                with state.airborne_lock:
                    state.landing_state["landing"] = False
                is_landing = False
                pid.release_auto_hold(pluto)

        track_active = is_airborne or is_landing

        if hold_corners is not None:
            with state.waypoint_lock:
                was_searching = state.waypoint_state["search_dir"] is not None
                if was_searching:
                    state.waypoint_state["search_dir"] = None
                    state.waypoint_state["search_start_t"] = 0.0
                    state.waypoint_state["waiting_id"] = None
                    state.waypoint_state["overtime"] = False
            if was_searching:
                pid._reset_pid_state(keep_integral=True)
                log_event("NAV", f"Found ID {target_wp_id} -- locking hover!")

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
                    h_min = 0.85 if is_landing else config.HEIGHT_SCALE_MIN
                    h_scale = max(h_min, min(config.HEIGHT_SCALE_MAX, tof_now / config.HEIGHT_REF_CM))
                    raw_x_err *= h_scale
                    raw_y_err *= h_scale

            if track_active:
                r_max = config.LAND_MAX_ADJUST if is_landing else config.HOVER_ROLL_MAX_ADJUST
                p_max = config.LAND_MAX_ADJUST if is_landing else config.HOVER_PITCH_MAX_ADJUST
                ok_x, app_r = pid.run_axis_pid(
                    pluto, "roll", "rcRoll", config.ROLL_TRIM, raw_x_err,
                    config.ROLL_DEADZONE_PX, config.KP_ROLL, config.KI_ROLL, config.KD_ROLL,
                    config.ROLL_DERIV_FILTER, config.INTEGRAL_ROLL_MAX, r_max,
                ) if config.ROLL_HOLD_ENABLED else (True, 0.0)

                ok_y, app_p = pid.run_axis_pid(
                    pluto, "pitch", "rcPitch", config.PITCH_TRIM, raw_y_err,
                    config.PITCH_DEADZONE_PX, config.KP_PITCH, config.KI_PITCH, config.KD_PITCH,
                    config.PITCH_DERIV_FILTER, config.INTEGRAL_PITCH_MAX, p_max,
                ) if config.PITCH_HOLD_ENABLED else (True, 0.0)

                yaw_hover_zone = (abs(raw_x_err) <= config.YAW_ALIGN_BOX_PX and abs(raw_y_err) <= config.YAW_ALIGN_BOX_PX)
                if config.YAW_HOLD_ENABLED and yaw_hover_zone:
                    cur_wp_act = cur_wp_step["dir"] if cur_wp_step is not None else "forward"
                    if cur_wp_act == "yaw_left":
                        target_yaw_deg = -90.0
                    elif cur_wp_act == "yaw_right":
                        target_yaw_deg = 90.0
                    elif cur_wp_act == "yaw_180":
                        target_yaw_deg = 180.0
                    elif cur_wp_act == "yaw_custom":
                        target_yaw_deg = float(cur_wp_step["dist_cm"]) if cur_wp_step is not None else 0.0
                    else:
                        target_yaw_deg = 0.0
                    ok_yaw, yaw_deg = pid.run_yaw_hold(pluto, hold_corners, target_yaw_deg=target_yaw_deg)
                elif config.YAW_HOLD_ENABLED:
                    yaw_deg = pid.pause_yaw_hold(pluto, hold_corners)
                    ok_yaw = True
                else:
                    ok_yaw, yaw_deg = True, 0.0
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

            if target_wp_id is not None and is_airborne and not is_landing:
                now_wp = time.time()
                in_box = (abs(raw_x_err) <= config.WAYPOINT_BOX_PX and abs(raw_y_err) <= config.WAYPOINT_BOX_PX)
                hold_sec = float(cur_wp_step["sec"]) if cur_wp_step is not None else config.WAYPOINT_HOLD_SEC
                switched_to = None
                started_search = None
                entered_overtime_wait = None
                completed_all_loops = False
                action_land = False
                action_photo = False
                action_height = None
                with state.waypoint_lock:
                    cur_wp_action = cur_wp_step["dir"] if cur_wp_step is not None else "forward"
                    cur_wp_val = float(cur_wp_step["dist_cm"]) if cur_wp_step is not None else 100.0
                    was_overtime = state.waypoint_state["overtime"]
                    if in_box or was_overtime:
                        if state.waypoint_state["last_t"] > 0.0:
                            state.waypoint_state["dwell_sec"] += min(0.25, now_wp - state.waypoint_state["last_t"])
                        state.waypoint_state["last_t"] = now_wp
                    else:
                        state.waypoint_state["last_t"] = 0.0
                    if in_box and cur_wp_action == "set_height":
                        h_key = (state.waypoint_state["loops_done"], state.waypoint_state["idx"])
                        if state.waypoint_state.get("_height_applied_key") != h_key:
                            state.waypoint_state["_height_applied_key"] = h_key
                            action_height = max(config.MIN_TARGET_ALTITUDE_CM, min(config.MAX_TARGET_ALTITUDE_CM, cur_wp_val))
                    dwell_now = state.waypoint_state["dwell_sec"]
                    is_ot = False
                    waiting_for = None
                    if dwell_now >= hold_sec:
                        if cur_wp_action == "land":
                            tight_center = (abs(raw_x_err) <= 25.0 and abs(raw_y_err) <= 25.0)
                            if tight_center or dwell_now >= hold_sec + 2.0:
                                state.waypoint_state["dwell_sec"] = 0.0
                                state.waypoint_state["last_t"] = 0.0
                                state.waypoint_state["overtime"] = False
                                state.waypoint_state["waiting_id"] = None
                                state.waypoint_state["search_dir"] = None
                                state.waypoint_state["search_start_t"] = 0.0
                                state.waypoint_state["_height_applied_key"] = None
                                action_land = True
                            else:
                                state.waypoint_state["overtime"] = True
                                is_ot = True
                                waiting_for = target_wp_id
                        else:
                            if not was_overtime and cur_wp_action == "photo":
                                action_photo = True
                            next_idx = (state.waypoint_state["idx"] + 1) % len(config.WAYPOINT_STEPS)
                            next_id = config.WAYPOINT_STEPS[next_idx]["id"]
                            if next_idx == 0:
                                state.waypoint_state["loops_done"] += 1
                                if config.WAYPOINT_MAX_LOOPS > 0 and state.waypoint_state["loops_done"] >= config.WAYPOINT_MAX_LOOPS:
                                    state.waypoint_state["dwell_sec"] = 0.0
                                    state.waypoint_state["last_t"] = 0.0
                                    state.waypoint_state["overtime"] = False
                                    state.waypoint_state["waiting_id"] = None
                                    state.waypoint_state["search_dir"] = None
                                    state.waypoint_state["search_start_t"] = 0.0
                                    state.waypoint_state["_height_applied_key"] = None
                                    completed_all_loops = True
                            if not completed_all_loops:
                                if next_id == target_wp_id or next_id in detected_ids:
                                    state.waypoint_state["idx"] = next_idx
                                    state.waypoint_state["dwell_sec"] = 0.0
                                    state.waypoint_state["last_t"] = 0.0
                                    state.waypoint_state["overtime"] = False
                                    state.waypoint_state["waiting_id"] = None
                                    state.waypoint_state["search_dir"] = None
                                    state.waypoint_state["search_start_t"] = 0.0
                                    state.waypoint_state["_height_applied_key"] = None
                                    switched_to = next_id
                                else:
                                    step_dir = cur_wp_action
                                    dist_cm = cur_wp_val
                                    if dist_cm < 0.0:
                                        flip = {"forward": "backward", "backward": "forward", "left": "right", "right": "left"}
                                        step_dir = flip.get(step_dir, step_dir)
                                    if step_dir in ("forward", "backward", "left", "right") and abs(dist_cm) > 0.0:
                                        state.waypoint_state["idx"] = next_idx
                                        state.waypoint_state["dwell_sec"] = 0.0
                                        state.waypoint_state["last_t"] = 0.0
                                        state.waypoint_state["overtime"] = False
                                        state.waypoint_state["waiting_id"] = next_id
                                        state.waypoint_state["search_dir"] = step_dir
                                        state.waypoint_state["search_start_t"] = now_wp
                                        state.waypoint_state["search_timeout_sec"] = max(1.0, abs(dist_cm) / 100.0 * config.NAV_SEC_PER_100CM)
                                        state.waypoint_state["_height_applied_key"] = None
                                        started_search = (step_dir, next_id, state.waypoint_state["search_timeout_sec"])
                                    else:
                                        if not state.waypoint_state["overtime"]:
                                            entered_overtime_wait = next_id
                                        state.waypoint_state["overtime"] = True
                                        state.waypoint_state["waiting_id"] = next_id
                                        is_ot = True
                                        waiting_for = next_id
                    loops_now = state.waypoint_state["loops_done"]
                loop_tag = f" [L{loops_now}/{config.WAYPOINT_MAX_LOOPS}]" if config.WAYPOINT_MAX_LOOPS > 0 else (f" [L{loops_now}]" if loops_now > 0 else "")
                if completed_all_loops:
                    log_event("WP", f"Completed {loops_now}/{config.WAYPOINT_MAX_LOOPS} loop(s) -- triggering auto land!")
                    trigger_auto_land()
                elif action_land:
                    log_event("WP", f"ID {target_wp_id} held {hold_sec:.0f}s -- action LAND")
                    trigger_auto_land()
                elif action_photo:
                    capture_photo(clean_frame)
                    log_event("WP", f"ID {target_wp_id} held {hold_sec:.0f}s -- action PHOTO")
                elif action_height is not None:
                    set_target_altitude(pluto, action_height)
                    log_event("WP", f"ID {target_wp_id} held {hold_sec:.0f}s -- action SET_HEIGHT {action_height:.0f}cm")
                elif is_ot:
                    ot_sec = max(0.0, dwell_now - hold_sec)
                    cv2.putText(frame, f"WP ID {target_wp_id}: OVERTIME +{ot_sec:.1f}s (wait ID {waiting_for}){loop_tag}", (10, 26),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 140, 255), 2)
                else:
                    cv2.putText(frame, f"WP ID {target_wp_id}: {dwell_now:.1f}/{hold_sec:.0f}s{loop_tag}", (10, 26),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 180) if in_box else (0, 200, 255), 2)
                if entered_overtime_wait is not None:
                    log_event("WP", f"ID {target_wp_id} held {hold_sec:.0f}s -- OVERTIME (ID {entered_overtime_wait} not in FOV)")
                if started_search is not None:
                    pid._reset_pid_state(keep_integral=True)
                    log_event("NAV", f"ID {target_wp_id} -> blind SEARCH '{started_search[0]}' for ID {started_search[1]} (max {started_search[2]:.1f}s)")
                if switched_to is not None:
                    pid._reset_pid_state(keep_integral=True)
                    log_event("WP", f"ID {target_wp_id} -> switching to ID {switched_to}")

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
            active_search_dir = None
            active_search_start = 0.0
            if target_wp_id is not None:
                with state.waypoint_lock:
                    state.waypoint_state["last_t"] = 0.0
                    active_search_dir = state.waypoint_state["search_dir"]
                    active_search_start = state.waypoint_state["search_start_t"]

            if active_search_dir and is_airborne and not is_landing:
                with state.waypoint_lock:
                    active_timeout = float(state.waypoint_state.get("search_timeout_sec", config.NAV_SEARCH_TIMEOUT_SEC))
                elapsed = time.time() - active_search_start
                if elapsed < active_timeout:
                    r_cmd = config.RC_NEUTRAL + config.ROLL_TRIM
                    p_cmd = config.RC_NEUTRAL + config.PITCH_TRIM
                    if active_search_dir == "forward":
                        p_cmd += config.NAV_SEARCH_RC
                    elif active_search_dir == "backward":
                        p_cmd -= config.NAV_SEARCH_RC
                    elif active_search_dir == "right":
                        r_cmd += config.NAV_SEARCH_RC
                    elif active_search_dir == "left":
                        r_cmd -= config.NAV_SEARCH_RC
                    set_rc_axis(pluto, "rcRoll", r_cmd)
                    set_rc_axis(pluto, "rcPitch", p_cmd)
                    set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
                    cv2.putText(
                        frame,
                        f"NAV SEARCH {active_search_dir.upper()} -> ID {target_wp_id} ({elapsed:.1f}/{active_timeout:.1f}s)",
                        (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 200, 255), 2,
                    )
                    for marker_id in config.MARKER_ACTIONS:
                        state._tag_was_seen[marker_id] = marker_id in detected_ids
                    return frame
                else:
                    with state.waypoint_lock:
                        state.waypoint_state["search_dir"] = None
                        state.waypoint_state["search_start_t"] = 0.0
                    log_event("NAV", f"SEARCH TIMEOUT ({active_timeout:.1f}s) for ID {target_wp_id} -- neutralizing Roll/Pitch/Yaw!")
                    pid.release_auto_hold(pluto)
                    for marker_id in config.MARKER_ACTIONS:
                        state._tag_was_seen[marker_id] = marker_id in detected_ids
                    return frame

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
                log_event("VIS", f"Marker ID {target_wp_id if target_wp_id is not None else 0} lost -- neutralizing Roll/Pitch/Yaw (VL53L1X holds height)")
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
