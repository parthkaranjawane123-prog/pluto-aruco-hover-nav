"""
PID state, axis controllers, yaw wrap/hold, and smooth release.
"""

import math
import time

import numpy as np

import config
import state
from commands import set_rc_axis

_prev_error = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
_prev_applied = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
_prev_time = {"roll": time.time(), "pitch": time.time(), "yaw": time.time()}
_integral = {"roll": 0.0, "pitch": 0.0}
_filtered_d = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
_ab_pos = {"roll": 0.0, "pitch": 0.0}
_ab_vel = {"roll": 0.0, "pitch": 0.0}
_ab_init = {"roll": False, "pitch": False}
_yaw_turn_dir = 0


def _reset_pid_state(keep_integral=False):
    global _yaw_turn_dir
    now_t = time.time()
    for axis in ("roll", "pitch", "yaw"):
        _prev_error[axis] = 0.0
        _prev_applied[axis] = 0.0
        _prev_time[axis] = now_t
        _filtered_d[axis] = 0.0
    for axis in ("roll", "pitch"):
        _ab_pos[axis] = 0.0
        _ab_vel[axis] = 0.0
        _ab_init[axis] = False
    _yaw_turn_dir = 0
    if not keep_integral:
        _integral["roll"] = 0.0
        _integral["pitch"] = 0.0


def _slew_limit(axis, target_value, dt):
    max_step = config.RC_SLEW_MAX_PER_SEC * dt
    prev = _prev_applied[axis]
    delta = float(np.clip(target_value - prev, -max_step, max_step))
    new_val = prev + delta
    _prev_applied[axis] = new_val
    return new_val


def _integrate_with_antiwindup(axis, error, dt, ki, integral_max, output_max, last_applied, contained):
    if contained:
        _integral[axis] *= config.INTEGRAL_DECAY_WHEN_CONTAINED
    else:
        if not (abs(last_applied) >= output_max and np.sign(error) == np.sign(last_applied)):
            _integral[axis] += error * dt
        _integral[axis] = float(np.clip(_integral[axis], -integral_max, integral_max))
    return ki * _integral[axis]


def _reacq_frac():
    rt = state._reacquire_time["t"]
    if rt <= 0.0 or config.REACQ_RAMP_SEC <= 0.0:
        return 1.0
    progress = min(1.0, max(0.0, (time.time() - rt) / config.REACQ_RAMP_SEC))
    return config.REACQ_START_FRAC + (1.0 - config.REACQ_START_FRAC) * progress


def run_axis_pid(pluto, axis, rc_attr, trim, raw_error, deadzone, kp, ki, kd, d_filter, integral_max, max_adjust):
    now_t = time.time()
    dt = max(1e-3, now_t - _prev_time[axis])

    if config.AB_FILTER_ENABLED:
        # 2-state alpha-beta [pos, vel] filter for smooth derivative braking
        if not _ab_init[axis]:
            _ab_pos[axis] = raw_error
            _ab_vel[axis] = 0.0
            _ab_init[axis] = True
        else:
            pos_pred = _ab_pos[axis] + _ab_vel[axis] * dt
            resid = raw_error - pos_pred
            _ab_pos[axis] = pos_pred + config.AB_ALPHA * resid
            _ab_vel[axis] = _ab_vel[axis] + (config.AB_BETA / dt) * resid
        _filtered_d[axis] = _ab_vel[axis]
        ctrl_error = _ab_pos[axis] + _ab_vel[axis] * config.LATENCY_LEAD_SEC
    else:
        if _prev_error[axis] == 0.0:
            _prev_error[axis] = raw_error
        raw_d = (raw_error - _prev_error[axis]) / dt
        _filtered_d[axis] = d_filter * _filtered_d[axis] + (1.0 - d_filter) * raw_d
        ctrl_error = raw_error

    contained = abs(ctrl_error) <= deadzone
    if contained and deadzone > 0.0:
        effective_err = float(ctrl_error * config.SOFT_DEADZONE_P_FRAC * (abs(ctrl_error) / deadzone))
    else:
        effective_err = float(np.sign(ctrl_error) * max(0.0, abs(ctrl_error) - deadzone * (1.0 - config.SOFT_DEADZONE_P_FRAC)))

    eff_max = max_adjust * _reacq_frac()
    in_transit = config.WAYPOINT_LOOP_ENABLED and (abs(ctrl_error) > config.TRANSIT_ERR_CAP_PX)
    if in_transit:
        eff_max = min(eff_max, config.TRANSIT_MAX_ADJUST)
        p_err = float(np.clip(effective_err, -config.TRANSIT_ERR_CAP_PX, config.TRANSIT_ERR_CAP_PX))
    else:
        p_err = effective_err
    p_term = kp * p_err
    vel_now = _filtered_d[axis]
    approaching_fast = (abs(ctrl_error) <= config.BRAKE_ZONE_PX) and (ctrl_error * vel_now < 0.0) and (abs(vel_now) > config.BRAKE_VEL_THRESH)
    kd_eff = kd * config.BRAKE_KD_MULT if approaching_fast else kd
    # Keep D-braking active inside deadzone if crossing center fast; mute only when settled
    if contained and abs(vel_now) <= config.BRAKE_DEADZONE_VEL_PXS:
        d_term = 0.0
    else:
        d_term = kd_eff * vel_now
    i_term = _integrate_with_antiwindup(
        axis, 0.0 if in_transit else effective_err, dt, ki, integral_max, eff_max, _prev_applied[axis], contained
    )
    batt_scale = 1.0
    if config.BATT_SCALE_ENABLED:
        with state._telemetry_lock:
            batt_v = state._telemetry_snapshot.get("battery_v")
        if batt_v is not None and 2.8 <= batt_v <= 4.35:
            batt_scale = max(config.BATT_SCALE_MIN, min(config.BATT_SCALE_MAX, config.BATT_REF_V / batt_v))
    adjust = float(np.clip((-(p_term + d_term) - i_term) * batt_scale, -eff_max, eff_max))

    _prev_error[axis] = raw_error
    _prev_time[axis] = now_t

    with state.auto_override_lock:
        overridden = time.time() < state.auto_override_until[axis]

    if overridden:
        applied = 0.0
        _prev_applied[axis] = 0.0
        _filtered_d[axis] = 0.0
        _integral[axis] = 0.0
        _ab_init[axis] = False
    else:
        applied = _slew_limit(axis, adjust, dt)
        set_rc_axis(pluto, rc_attr, config.RC_NEUTRAL + trim + applied)

    return contained, applied


def _wrap_angle_deg(deg):
    return (deg + 180.0) % 360.0 - 180.0


def _marker_yaw_deg(marker_corners):
    c = marker_corners[0]
    # Top edge vector (corner 0 -> corner 1) gives marker orientation in image
    dx = float(c[1][0] - c[0][0])
    dy = float(c[1][1] - c[0][1])
    angle_deg = math.degrees(math.atan2(dy, dx))
    if config.INVERT_YAW:
        angle_deg = -angle_deg
    return angle_deg


def pause_yaw_hold(pluto, marker_corners=None):
    """Hold neutral yaw while travelling between tags so heading stays steady."""
    global _yaw_turn_dir
    _prev_error["yaw"] = 0.0
    _prev_applied["yaw"] = 0.0
    _filtered_d["yaw"] = 0.0
    _prev_time["yaw"] = time.time()
    _yaw_turn_dir = 0
    with state.auto_override_lock:
        overridden = time.time() < state.auto_override_until["yaw"]
    if not overridden:
        set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)
    return _marker_yaw_deg(marker_corners) if marker_corners is not None else 0.0


def run_yaw_hold(pluto, marker_corners, target_yaw_deg=0.0):
    global _yaw_turn_dir
    angle_deg = _wrap_angle_deg(_marker_yaw_deg(marker_corners) - target_yaw_deg)

    now_t = time.time()
    dt = max(1e-3, now_t - _prev_time["yaw"])
    if _prev_error["yaw"] == 0.0:
        _prev_error["yaw"] = angle_deg
    raw_d = _wrap_angle_deg(angle_deg - _prev_error["yaw"]) / dt
    _filtered_d["yaw"] = config.YAW_DERIV_FILTER * _filtered_d["yaw"] + (1.0 - config.YAW_DERIV_FILTER) * raw_d

    # Latch turn direction near +/-180 deg so noise never reverses a 180-deg turn
    if abs(angle_deg) >= config.YAW_180_LATCH_ENTER_DEG:
        if _yaw_turn_dir == 0:
            _yaw_turn_dir = 1 if angle_deg >= 0.0 else -1
    elif abs(angle_deg) <= config.YAW_180_LATCH_EXIT_DEG:
        _yaw_turn_dir = 0

    eff_angle = _yaw_turn_dir * abs(angle_deg) if _yaw_turn_dir != 0 else angle_deg
    contained = abs(eff_angle) <= config.YAW_DEADZONE_DEG
    effective_err = float(np.sign(eff_angle) * max(0.0, abs(eff_angle) - config.YAW_DEADZONE_DEG))
    eff_yaw_max = config.HOVER_YAW_MAX_ADJUST * _reacq_frac()
    adjust = float(np.clip(-(config.KP_YAW * effective_err + config.KD_YAW * _filtered_d["yaw"]),
                           -eff_yaw_max, eff_yaw_max))

    _prev_error["yaw"] = angle_deg
    _prev_time["yaw"] = now_t

    with state.auto_override_lock:
        overridden = time.time() < state.auto_override_until["yaw"]

    if overridden:
        _prev_applied["yaw"] = 0.0
        _filtered_d["yaw"] = 0.0
        _yaw_turn_dir = 0
    else:
        applied = _slew_limit("yaw", adjust, dt)
        set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM + applied)

    return contained, angle_deg


def release_auto_hold(pluto):
    start_roll = _prev_applied["roll"]
    start_pitch = _prev_applied["pitch"]
    start_yaw = _prev_applied["yaw"]

    for i in range(config.RELEASE_RAMP_STEPS, 0, -1):
        frac = i / config.RELEASE_RAMP_STEPS
        set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM + start_roll * frac)
        set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM + start_pitch * frac)
        set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM + start_yaw * frac)
        time.sleep(config.RELEASE_RAMP_STEP_SEC)

    set_rc_axis(pluto, "rcRoll", config.RC_NEUTRAL + config.ROLL_TRIM)
    set_rc_axis(pluto, "rcPitch", config.RC_NEUTRAL + config.PITCH_TRIM)
    set_rc_axis(pluto, "rcYaw", config.RC_NEUTRAL + config.YAW_TRIM)

    with state.hover_lock:
        state.hover_state["active"] = False
        state.hover_state["missed"] = 0
    kept_roll = _integral["roll"]
    kept_pitch = _integral["pitch"]
    _reset_pid_state()
    _integral["roll"] = kept_roll * config.INTEGRAL_KEEP_ON_RELEASE
    _integral["pitch"] = kept_pitch * config.INTEGRAL_KEEP_ON_RELEASE
    state._release_time["t"] = time.time()
