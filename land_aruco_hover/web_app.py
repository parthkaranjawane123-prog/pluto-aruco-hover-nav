"""
Web UI server for Pluto Downward ArUco Hover Control.
Serves the dashboard (Flight, Sensors, Tuning tabs), MJPEG video feed,
and REST APIs backed by the split hover modules.
"""

import argparse
import atexit
import json
import os
import signal
import sys
import threading
import time
import webbrowser

import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template, request

import camera
import commands
import config
import logger
import pluto_link
import state
import telemetry
import vision

app = Flask(__name__)

_state_lock = threading.Lock()
_pluto = None
_cam = None
_video_started = False
_drone_threads_started = False
_video_source = config.VIDEO_SOURCE
_usb_device = config.USB_DEVICE


_video_thread = None
_cleanup_lock = threading.Lock()
_cleanup_done = False


def _cleanup():
    global _cleanup_done
    with _cleanup_lock:
        if _cleanup_done:
            return
        _cleanup_done = True

    state.stop_event.set()
    with state._pulse_lock:
        for t in state._pulse_timers.values():
            if t is not None:
                t.cancel()

    if _pluto is not None:
        with state.airborne_lock:
            still_airborne = state.airborne_state["airborne"]
            state.airborne_state["airborne"] = False
        tof_cm = _pluto.get_tof_cm()
        tof_age = _pluto.get_tof_age()
        land_elapsed = time.time() - state._last_land_time["t"]
        recent_land = (state._last_land_time["t"] > 0.0 and land_elapsed < 6.0)
        tof_air = (tof_cm is not None and tof_age is not None and tof_age < config.TOF_MAX_AGE_SEC and tof_cm > 10.0)
        if still_airborne or tof_air or recent_land:
            if still_airborne:
                commands.safe_drone_call(_pluto, "land")
                wait_sec = 6.0
            elif recent_land and not tof_air:
                wait_sec = max(0.0, 6.0 - land_elapsed)
            else:
                wait_sec = 6.0
            deadline = time.time() + wait_sec
            while time.time() < deadline:
                tof_now = _pluto.get_tof_cm()
                tof_age_now = _pluto.get_tof_age()
                if tof_now is not None and tof_age_now is not None and tof_age_now < config.TOF_MAX_AGE_SEC and tof_now < 10.0:
                    break
                time.sleep(0.1)
        commands.neutralize_rc_axes(_pluto)
        commands.safe_drone_call(_pluto, "disarm")
        commands.safe_drone_call(_pluto, "disconnect")

    logger._close_video_writer()


def _signal_handler(signum, frame):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    _cleanup()
    sys.exit(0)


atexit.register(_cleanup)
signal.signal(signal.SIGINT, _signal_handler)
if hasattr(signal, "SIGTERM"):
    signal.signal(signal.SIGTERM, _signal_handler)


def _start_video_if_needed(source=None, usb_device=None, force_restart=False):
    global _cam, _video_started, _video_source, _usb_device, _video_thread
    with _state_lock:
        new_source = source or _video_source
        new_device = str(usb_device) if usb_device is not None else _usb_device
        if _video_started and not force_restart and new_source == _video_source and new_device == _usb_device:
            return

        if _video_started:
            state.video_stop_event.set()
            if _video_thread is not None and _video_thread.is_alive():
                _video_thread.join(timeout=2.0)
            state.video_stop_event.clear()
            with state.frame_lock:
                state.latest_frame = None
            with state.display_lock:
                state.latest_display_frame = None
            _cam = None
            _video_started = False

        _video_source = new_source
        _usb_device = new_device

        if _video_source == "pluto":
            if camera.LWDrone is None or camera.av is None:
                raise RuntimeError("--source pluto requires 'av' and 'plutocam'")
            _cam = camera.LWDrone()
            _video_thread = threading.Thread(target=camera.video_loop, args=(_cam,), daemon=True)
        else:
            _video_thread = threading.Thread(target=camera.usb_video_loop, args=(_usb_device,), daemon=True)
        _video_thread.start()
        _video_started = True
        logger.log_event("WEB", f"Video thread started (source={_video_source}, device={_usb_device})")


def _ensure_pluto():
    global _pluto, _drone_threads_started
    with _state_lock:
        if _pluto is None:
            _pluto = pluto_link.PlutoWithToF()
        if not _drone_threads_started:
            detector = vision.create_aruco_detector()
            threading.Thread(target=commands.command_worker, args=(_pluto,), daemon=True).start()
            threading.Thread(target=telemetry.telemetry_loop, args=(_pluto,), daemon=True).start()
            threading.Thread(target=telemetry.imu_loop, args=(_pluto,), daemon=True).start()
            threading.Thread(target=vision.detection_loop, args=(detector, _pluto), daemon=True).start()
            _drone_threads_started = True
        return _pluto


def _make_placeholder_jpeg(text="Waiting for camera feed..."):
    img = np.zeros((360, 640, 3), dtype=np.uint8)
    img[:] = (22, 27, 34)
    cv2.putText(img, text, (130, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (148, 163, 184), 2)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return buf.tobytes() if ok else b""


_PLACEHOLDER_JPEG = _make_placeholder_jpeg()


def _mjpeg_generator():
    while not state.stop_event.is_set():
        with state.display_lock:
            frame = state.latest_display_frame.copy() if state.latest_display_frame is not None else None
        if frame is None:
            with state.frame_lock:
                frame = state.latest_frame.copy() if state.latest_frame is not None else None

        if frame is not None:
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            jpg = buf.tobytes() if ok else _PLACEHOLDER_JPEG
        else:
            jpg = _PLACEHOLDER_JPEG

        yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
        time.sleep(0.04)


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/video_feed")
def video_feed():
    return Response(_mjpeg_generator(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/devices")
def api_devices():
    devices = camera._list_dshow_video_devices() if camera.IS_WINDOWS else []
    return jsonify({"devices": [{"index": str(i), "name": name} for i, name in enumerate(devices)]})


@app.route("/api/state")
def api_state():
    snap = telemetry.get_telemetry_snapshot(_pluto)
    snap["video_started"] = _video_started
    snap["video_source"] = _video_source
    snap["usb_device"] = _usb_device
    return jsonify(snap)


@app.route("/api/connect", methods=["POST"])
def api_connect():
    data = request.get_json(silent=True) or {}
    source = data.get("source", _video_source)
    usb_device = data.get("usb_device", _usb_device)

    try:
        _start_video_if_needed(source=source, usb_device=usb_device)
        pluto = _ensure_pluto()
        if not getattr(pluto, "connected", False):
            try:
                pluto.disconnect()
            except Exception:
                pass
            if source == "pluto":
                pluto.cam()
            pluto.connect()
            if not pluto.connected:
                return jsonify({"ok": False, "error": "Could not connect to Pluto Wi-Fi"}), 502
            pluto.devOn()
            with pluto._lock:
                pluto.rcPitch = config.RC_NEUTRAL + config.PITCH_TRIM
                pluto.rcRoll = config.RC_NEUTRAL + config.ROLL_TRIM
                pluto.rcYaw = config.RC_NEUTRAL + config.YAW_TRIM
                pluto.rcThrottle = config.RC_NEUTRAL
                pluto.rcAUX1 = 1900  # Outside MAG (900-1300) & HEADFREE (1300-1700) so rcYaw works normally
            logger.log_event("WEB", f"Connected to Pluto (source={source})")
        return jsonify({"ok": True})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 500


@app.route("/api/start_video", methods=["POST"])
def api_start_video():
    data = request.get_json(silent=True) or {}
    try:
        _start_video_if_needed(
            source=data.get("source"),
            usb_device=data.get("usb_device"),
            force_restart=bool(data.get("force_restart", True)),
        )
        _ensure_pluto()
        return jsonify({"ok": True})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 500


@app.route("/api/command", methods=["POST"])
def api_command():
    data = request.get_json(silent=True) or {}
    cmd = data.get("command")
    pluto = _ensure_pluto()

    if cmd == "takeoff":
        if not getattr(pluto, "connected", False):
            logger.log_event("WARN", "Ignored takeoff/arm -- drone is DISCONNECTED")
            return jsonify({"ok": False, "error": "Drone is disconnected — connect first"}), 400
        ok = commands.trigger_auto_takeoff()
        return jsonify({"ok": True, "triggered": ok})
    elif cmd == "land":
        if not getattr(pluto, "connected", False):
            with state.airborne_lock:
                state.airborne_state["airborne"] = False
                state.landing_state["landing"] = False
            return jsonify({"ok": False, "error": "Drone is disconnected"}), 400
        commands.trigger_auto_land()
        return jsonify({"ok": True})
    elif cmd == "disarm":
        with state.airborne_lock:
            state.airborne_state["airborne"] = False
            state.landing_state["landing"] = False
        with state.hover_lock:
            state.hover_state["active"] = False
        commands.clear_command_queue()
        commands.neutralize_rc_axes(pluto)
        commands.safe_drone_call(pluto, "disarm")
        logger.log_event("CMD", "Emergency DISARM from Web UI")
        return jsonify({"ok": True})
    elif cmd == "photo":
        with state.frame_lock:
            fc = state.latest_frame.copy() if state.latest_frame is not None else None
        if fc is not None:
            commands.capture_photo(fc)
            return jsonify({"ok": True})
        return jsonify({"ok": False, "error": "No frame available"}), 400
    elif cmd in ("forward", "backward", "left", "right", "left_yaw", "right_yaw"):
        if not getattr(pluto, "connected", False):
            return jsonify({"ok": False, "error": "Drone is disconnected"}), 400
        commands.pulse_command(cmd)
        return jsonify({"ok": True})
    elif cmd == "yaw_trim_reset":
        config.YAW_TRIM = 0
        commands.set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL)
        return jsonify({"ok": True})
    return jsonify({"ok": False, "error": f"Unknown command: {cmd}"}), 400


@app.route("/api/set_height", methods=["POST"])
def api_set_height():
    data = request.get_json(silent=True) or {}
    pluto = _ensure_pluto()
    if "delta_cm" in data:
        commands.adjust_target_altitude(pluto, int(data["delta_cm"]))
    elif "height_cm" in data:
        commands.set_target_altitude(pluto, int(data["height_cm"]))
    else:
        return jsonify({"ok": False, "error": "Provide height_cm or delta_cm"}), 400
    return jsonify({"ok": True, "target_altitude_cm": commands.get_target_altitude()})


@app.route("/api/tuning", methods=["POST"])
def api_tuning():
    data = request.get_json(silent=True) or {}
    config.apply_tuning_config(data)
    logger.log_event("TUNING", f"Updated tuning from Web UI: {list(data.keys())}")
    return jsonify({"ok": True, "tuning": telemetry.get_telemetry_snapshot(_pluto)["tuning"]})


@app.route("/api/waypoints", methods=["POST"])
def api_waypoints():
    data = request.get_json(silent=True) or {}
    items = data.get("items")
    enabled = data.get("enabled", config.WAYPOINT_LOOP_ENABLED)
    max_loops = data.get("max_loops")
    if not isinstance(items, list):
        return jsonify({"ok": False, "error": "items must be a list"}), 400
    try:
        old_steps = list(config.WAYPOINT_STEPS)
        with state.waypoint_lock:
            old_idx = state.waypoint_state["idx"] % len(old_steps) if old_steps else 0
            old_cur_id = old_steps[old_idx]["id"] if old_steps else None
        config.set_waypoint_config(items, enabled=enabled, max_loops=max_loops)
        for mid in config.WAYPOINT_IDS:
            state._tag_was_seen.setdefault(mid, False)
        with state.waypoint_lock:
            new_steps = config.WAYPOINT_STEPS
            if old_cur_id is not None and old_idx < len(new_steps) and new_steps[old_idx]["id"] == old_cur_id:
                new_idx = old_idx
                kept_note = f"kept step #{new_idx + 1} (ID{old_cur_id})"
            elif old_cur_id is not None and old_cur_id in config.WAYPOINT_IDS:
                new_idx = config.WAYPOINT_IDS.index(old_cur_id)
                state.waypoint_state["idx"] = new_idx
                kept_note = f"kept ID{old_cur_id} (step #{new_idx + 1})"
            else:
                state.waypoint_state["idx"] = 0
                state.waypoint_state["dwell_sec"] = 0.0
                state.waypoint_state["last_t"] = 0.0
                state.waypoint_state["overtime"] = False
                state.waypoint_state["waiting_id"] = None
                state.waypoint_state["search_dir"] = None
                state.waypoint_state["search_start_t"] = 0.0
                state.waypoint_state["loops_done"] = 0
                kept_note = "reset to start"
            if state.waypoint_state["waiting_id"] is not None and state.waypoint_state["waiting_id"] not in config.WAYPOINT_IDS:
                cur_i = state.waypoint_state["idx"] % len(new_steps)
                state.waypoint_state["waiting_id"] = new_steps[(cur_i + 1) % len(new_steps)]["id"]
                state.waypoint_state["search_dir"] = None
                state.waypoint_state["search_start_t"] = 0.0
        route_str = " -> ".join(
            f"ID{s['id']}({s['sec']:.0f}s,{s['dir']})"
            for s in config.WAYPOINT_STEPS
        )
        loop_lbl = "inf" if config.WAYPOINT_MAX_LOOPS == 0 else str(config.WAYPOINT_MAX_LOOPS)
        logger.log_event("WP", f"Updated 4x4 route from Web UI ({kept_note}, enabled={config.WAYPOINT_LOOP_ENABLED}, loops={loop_lbl}): {route_str}")
        return jsonify({"ok": True, "waypoint": telemetry.get_telemetry_snapshot(_pluto)["waypoint"]})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


_PRESETS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mission_presets.json")


def _load_presets():
    if os.path.exists(_PRESETS_PATH):
        try:
            with open(_PRESETS_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}
    return {}


def _save_presets(presets):
    with open(_PRESETS_PATH, "w", encoding="utf-8") as f:
        json.dump(presets, f, indent=2)


@app.route("/api/presets", methods=["GET", "POST"])
def api_presets():
    if request.method == "GET":
        return jsonify({"ok": True, "presets": _load_presets()})
    data = request.get_json(silent=True) or {}
    name = str(data.get("name", "")).strip()[:40]
    items = data.get("items")
    if not name:
        return jsonify({"ok": False, "error": "Preset name is required"}), 400
    if not isinstance(items, list) or not items:
        return jsonify({"ok": False, "error": "Route items must be a non-empty list"}), 400
    presets = _load_presets()
    presets[name] = {
        "enabled": bool(data.get("enabled", True)),
        "max_loops": max(0, int(data.get("max_loops", 0) or 0)),
        "items": items,
    }
    _save_presets(presets)
    logger.log_event("WP", f"Saved mission preset '{name}' ({len(items)} steps)")
    return jsonify({"ok": True, "presets": presets})


@app.route("/api/presets/<path:name>", methods=["DELETE"])
def api_delete_preset(name):
    presets = _load_presets()
    if name not in presets:
        return jsonify({"ok": False, "error": "Preset not found"}), 404
    del presets[name]
    _save_presets(presets)
    logger.log_event("WP", f"Deleted mission preset '{name}'")
    return jsonify({"ok": True, "presets": presets})


def main():
    global _video_source, _usb_device
    ap = argparse.ArgumentParser(description="Web UI for Pluto Downward ArUco Hover.")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--source", choices=("usb", "pluto"), default=config.VIDEO_SOURCE)
    ap.add_argument("--usb-device", default=config.USB_DEVICE)
    ap.add_argument("--auto-start", action="store_true", help="Start video and detection immediately on launch")
    ap.add_argument("--no-browser", action="store_true", help="Do not automatically open the browser")
    args = ap.parse_args()

    _video_source = args.source
    _usb_device = args.usb_device
    logger.log_event(
        "CONFIG",
        f"Web session | source={_video_source} dev={_usb_device} target_alt={config.TARGET_ALTITUDE_CM}cm "
        f"trims=(R:{config.ROLL_TRIM},P:{config.PITCH_TRIM},Y:{config.YAW_TRIM}) "
        f"invert=(R:{config.INVERT_ROLL},P:{config.INVERT_PITCH})",
    )
    _ensure_pluto()
    if args.auto_start:
        _start_video_if_needed(source=_video_source, usb_device=_usb_device)

    url = f"http://{args.host}:{args.port}"
    print(f"[WEB] Downward ArUco Hover UI running at {url}")
    if not args.no_browser:
        t = threading.Timer(0.8, lambda: webbrowser.open(url))
        t.daemon = True
        t.start()
    app.run(host=args.host, port=args.port, debug=False, use_reloader=False, threaded=True)


if __name__ == "__main__":
    main()
