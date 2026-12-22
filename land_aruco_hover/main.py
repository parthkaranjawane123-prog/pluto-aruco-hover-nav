"""
Pluto Downward ArUco Hover Control (ws28py VL53L1X + Downward Camera)
=======================================================================
Adapted from Advance QR code Control (wall-hover) for floor-mounted ArUco
hovering with a downward-facing camera and downward VL53L1X ToF sensor.

Axis mapping (downward camera, top of image = drone nose):
  - Image X error (frame_cx - marker_cx) -> Roll  (left / right)
  - Image Y error (frame_cy - marker_cy) -> Pitch (forward / backward)
  - Marker 2D angle (top-edge yaw)       -> Yaw   (heading alignment, optional)
  - Altitude                             -> Onboard ws28py VL53L1X alt-hold via
                                            set_height (MSP 227)

Marker actions:
  ID 0 -> hover hold (Roll + Pitch + optional Yaw over tag)
  (Arm / Takeoff / Land are controlled manually via Web UI or keyboard)

Controls:
  SPACE      Arm + Takeoff (sets height to TARGET_ALTITUDE_CM)
  X          Land
  Z          Emergency motor cut (disarm)
  W / S      Manual Forward / Backward pitch nudge
  A / D      Manual Left / Right roll nudge
  UP / DOWN  Adjust target height +/-5 cm (sends MSP 227 set_height)
  LEFT/RIGHT Manual Yaw left / right
  J / L / K  Live Yaw trim -10 / +10 / reset
  P          Take a photo
  Q          Quit (lands first if airborne)
"""

import argparse
import sys
import threading
import time

import cv2

import camera
import commands
import config
import logger
import pluto_link
import state
import telemetry
import vision


def main():
    ap = argparse.ArgumentParser(description="Pluto downward ArUco hover (ws28py VL53L1X + downward cam).")
    ap.add_argument("--source", choices=("usb", "pluto"), default=config.VIDEO_SOURCE)
    ap.add_argument("--usb-device", default=config.USB_DEVICE)
    args = ap.parse_args()
    config.VIDEO_SOURCE = args.source
    config.USB_DEVICE = args.usb_device

    if config.VIDEO_SOURCE == "pluto" and (camera.av is None or camera.LWDrone is None):
        print("[FATAL] --source pluto requires 'av' and 'plutocam'.")
        sys.exit(1)

    detector = vision.create_aruco_detector()

    pluto = pluto_link.PlutoWithToF()
    if config.VIDEO_SOURCE == "pluto":
        pluto.cam()
    pluto.connect()
    if not pluto.connected:
        print("[FATAL] Could not connect to Pluto.")
        sys.exit(1)

    pluto.devOn()
    with pluto._lock:
        pluto.rcPitch = config.RC_NEUTRAL + config.PITCH_TRIM
        pluto.rcRoll = config.RC_NEUTRAL + config.ROLL_TRIM
        pluto.rcYaw = config.RC_NEUTRAL + config.YAW_TRIM
        pluto.rcThrottle = config.RC_NEUTRAL
        pluto.rcAUX1 = 1900  # Outside MAG (900-1300) & HEADFREE (1300-1700) so rcYaw works normally

    if config.VIDEO_SOURCE == "pluto":
        cam = camera.LWDrone()
        threading.Thread(target=camera.video_loop, args=(cam,), daemon=True).start()
    else:
        cam = None
        threading.Thread(target=camera.usb_video_loop, args=(config.USB_DEVICE,), daemon=True).start()

    threading.Thread(target=commands.command_worker, args=(pluto,), daemon=True).start()
    threading.Thread(target=telemetry.telemetry_loop, args=(pluto,), daemon=True).start()
    threading.Thread(target=telemetry.imu_loop, args=(pluto,), daemon=True).start()
    threading.Thread(target=vision.detection_loop, args=(detector, pluto), daemon=True).start()

    window_name = "Pluto Downward ArUco Hover"
    cv2.namedWindow(window_name)
    logger.log_event("STARTUP", f"Started downward ArUco hover | source={config.VIDEO_SOURCE} | target_alt={config.TARGET_ALTITUDE_CM}cm")

    try:
        while not state.stop_event.is_set():
            key = cv2.waitKeyEx(1)
            with state.display_lock:
                frame = state.latest_display_frame.copy() if state.latest_display_frame is not None else None
            if frame is not None:
                h, w = frame.shape[:2]
                small = cv2.resize(frame, (config.DISPLAY_WIDTH, int(h * (config.DISPLAY_WIDTH / w))))
                cv2.imshow(window_name, small)

            key_char = key & 0xFF
            if 65 <= key_char <= 90:
                key_char += 32

            if key_char == ord("q"):
                break
            elif key_char == ord(" "):
                commands.trigger_auto_takeoff()
            elif key_char == ord("x"):
                commands.trigger_auto_land()
            elif key_char == ord("z"):
                with state.airborne_lock:
                    state.airborne_state["airborne"] = False
                    state.landing_state["landing"] = False
                with state.hover_lock:
                    state.hover_state["active"] = False
                commands.neutralize_rc_axes(pluto)
                commands.safe_drone_call(pluto, "disarm")
            elif key_char == ord("p"):
                with state.frame_lock:
                    fc = state.latest_frame.copy() if state.latest_frame is not None else None
                if fc is not None:
                    commands.capture_photo(fc)
            elif key_char == ord("w"):
                commands.pulse_command("forward", duration=0.15)
            elif key_char == ord("s"):
                commands.pulse_command("backward", duration=0.15)
            elif key_char == ord("a"):
                commands.pulse_command("left", duration=config.MANUAL_ROLL_PULSE_DURATION)
            elif key_char == ord("d"):
                commands.pulse_command("right", duration=config.MANUAL_ROLL_PULSE_DURATION)
            elif key_char == ord("j"):
                config.YAW_TRIM -= 10
                commands.set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
            elif key_char == ord("l"):
                config.YAW_TRIM += 10
                commands.set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
            elif key_char == ord("k"):
                config.YAW_TRIM = 0
                commands.set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL)
            elif key in state.ARROW_UP:
                commands.adjust_target_altitude(pluto, +5)
            elif key in state.ARROW_DOWN:
                commands.adjust_target_altitude(pluto, -5)
            elif key in state.ARROW_LEFT:
                commands.pulse_command("left_yaw")
            elif key in state.ARROW_RIGHT:
                commands.pulse_command("right_yaw")
    except KeyboardInterrupt:
        pass
    finally:
        state.stop_event.set()
        with state._pulse_lock:
            for t in state._pulse_timers.values():
                if t is not None:
                    t.cancel()
        if cam is not None:
            cam.stop_video_stream()
        with state.airborne_lock:
            still_airborne = state.airborne_state["airborne"]
        tof_cm = pluto.get_tof_cm()
        tof_age = pluto.get_tof_age()
        land_elapsed = time.time() - state._last_land_time["t"]
        recent_land = (state._last_land_time["t"] > 0.0 and land_elapsed < 6.0)
        tof_air = (tof_cm is not None and tof_age is not None and tof_age < config.TOF_MAX_AGE_SEC and tof_cm > 10.0)
        if still_airborne or tof_air or recent_land:
            if still_airborne:
                commands.safe_drone_call(pluto, "land")
                wait_sec = 6.0
            elif recent_land and not tof_air:
                wait_sec = max(0.0, 6.0 - land_elapsed)
            else:
                wait_sec = 6.0
            deadline = time.time() + wait_sec
            while time.time() < deadline:
                tof_now = pluto.get_tof_cm()
                tof_age_now = pluto.get_tof_age()
                if tof_now is not None and tof_age_now is not None and tof_age_now < config.TOF_MAX_AGE_SEC and tof_now < 10.0:
                    break
                time.sleep(0.1)
        commands.neutralize_rc_axes(pluto)
        commands.safe_drone_call(pluto, "disarm")
        commands.safe_drone_call(pluto, "disconnect")
        logger._close_video_writer()
        cv2.destroyAllWindows()
        print("[OK] Stopped, disarmed, disconnected.")


if __name__ == "__main__":
    main()
