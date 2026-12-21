#ifndef ELQ_PARAMS_H
#define ELQ_PARAMS_H

#define ELQ_PARAM_LAYOUT 16

#define ELQ_PARAM_LIST(X) \
   \
  X(xy_k,            0.0096f,  0.002f,  0.05f,   "m/s^2 per RC of roll/pitch stick (p1 fit)") \
  X(xy_tau,          0.11f,    0.02f,   0.5f,    "attitude lag, s") \
  X(xy_drag,         0.05f,    0.0f,    2.0f,    "linear drag, 1/s") \
  X(xy_K_i,          0.0f,     -1e4f,   1e4f,    "LQR gain on the integral (m/s^2 per m s)") \
  X(xy_K_p,          0.0f,     -1e4f,   1e4f,    "LQR gain on position error (m/s^2 per m)") \
  X(xy_K_v,          0.0f,     -1e4f,   1e4f,    "LQR gain on velocity error") \
  X(xy_K_a,          0.0f,     -1e4f,   1e4f,    "LQR gain on acceleration error") \
  X(xy_u_lim,        120.0f,   10.0f,   300.0f,  "roll/pitch stick limit, RC from 1500") \
  X(xy_i_lim,        0.3f,     0.0f,    5.0f,    "integral clamp, m s") \
  X(xy_a_src,        0.0f,     0.0f,    1.0f,    "LQR acceleration state: 0 model, 1 measured tilt") \
  X(xy_a_lpf_hz,     8.0f,     0.5f,    50.0f,   "low-pass on the measured tilt acceleration, Hz") \
  X(xy_int_above,    0.15f,    0.0f,    2.0f,    "x/y integral runs only above this height, m") \
   \
  X(z_kfac,          10.98f,   2.0f,    40.0f,   "k_z numerator: g * 1.12 (thrust ~ throttle above 1000)") \
  X(z_tau,           0.05f,    0.01f,   0.5f,    "thrust lag, s") \
  X(z_drag,          0.3f,     0.0f,    3.0f,    "vertical drag, 1/s") \
  X(z_K_i,           0.0f,     -1e4f,   1e4f,    "LQR gain on the height integral") \
  X(z_K_p,           0.0f,     -1e4f,   1e4f,    "LQR gain on height error") \
  X(z_K_v,           0.0f,     -1e4f,   1e4f,    "LQR gain on climb-rate error") \
  X(z_K_a,           0.0f,     -1e4f,   1e4f,    "LQR gain on vertical acceleration error") \
  X(z_thr_min,       1150.0f,  1000.0f, 1600.0f, "throttle floor in flight, RC") \
  X(z_thr_max,       1900.0f,  1500.0f, 2000.0f, "throttle ceiling, RC") \
  X(z_i_lim,         1.0f,     0.0f,    5.0f,    "height integral clamp, m s") \
  X(z_lb,            2.0f,     0.0f,    50.0f,   "vertical disturbance observer bandwidth, 1/s (0 = off)") \
  X(z_b_lim,         4.0f,     0.0f,    9.0f,    "vertical disturbance clamp, m/s^2") \
  X(z_int_above,     0.15f,    0.0f,    2.0f,    "height integral runs only above this height, m") \
   \
  X(kf_xy_sig_a,     0.35f,    0.01f,   10.0f,   "x/y acceleration input noise, m/s^2") \
  X(kf_xy_sig_b,     0.08f,    0.0f,    5.0f,    "x/y acceleration bias random walk, m/s^2/sqrt(s)") \
  X(kf_cam_sig_xy,   0.006f,   0.0002f, 0.5f,    "camera x/y noise, m") \
  X(kf_gate,         0.25f,    0.02f,   5.0f,    "camera innovation gate, m (bigger = refused)") \
  X(kf_gate_n,       8.0f,     1.0f,    100.0f,  "refused poses in a row before re-anchoring on the camera") \
  X(kf_z_sig_a,      0.6f,     0.01f,   10.0f,   "vertical accelerometer noise, m/s^2") \
  X(kf_z_sig_ba,     0.05f,    0.0f,    5.0f,    "accelerometer z bias random walk, m/s^2/sqrt(s)") \
  X(kf_z_sig_bb,     0.03f,    0.0f,    5.0f,    "barometer bias random walk, m/sqrt(s)") \
  X(kf_cam_sig_z,    0.008f,   0.001f,  0.5f,    "camera height noise, m") \
  X(kf_baro_sig,     0.25f,    0.01f,   5.0f,    "barometer noise, m") \
  X(kf_tof_sig,      0.02f,    0.002f,  1.0f,    "down laser noise, m") \
  X(kf_use_baro,     1.0f,     0.0f,    1.0f,    "fuse the barometer") \
  X(kf_use_tof,      0.0f,     0.0f,    1.0f,    "fuse the down laser when it is healthy") \
  X(kf_max_age,      0.38f,    0.05f,   0.395f,  "poses older than this are dropped, s (buffer holds 0.40 s)") \
  X(yaw_k,           0.08f,    0.0f,    1.0f,    "camera yaw offset gain per pose") \
   \
  X(to_thr_start,    1550.0f,  1100.0f, 1800.0f, "take-off ramp start throttle, RC") \
  X(to_ramp,         30.0f,    5.0f,    400.0f,  "take-off ramp rate, RC/s") \
  X(to_liftoff_h,    0.05f,    0.01f,   0.3f,    "lift-off when the estimate is this high, m") \
  X(to_liftoff_acc,  0.8f,     0.1f,    5.0f,    "... or the vertical acceleration exceeds this 3 ticks running, m/s^2") \
  X(to_hover_max,    1850.0f,  1300.0f, 2000.0f, "ramp aborts (lands) above this throttle, RC") \
  X(to_climb_v,      0.15f,    0.05f,   1.0f,    "climb speed, m/s") \
  X(to_climb_a,      0.5f,     0.05f,   3.0f,    "climb acceleration, m/s^2") \
  X(to_h,            0.5f,     0.1f,    2.0f,    "take-off height, m") \
  X(hover_nom,       1650.0f,  1300.0f, 1900.0f, "hover throttle before lift-off is measured, RC") \
  X(land_v,          0.12f,    0.03f,   0.5f,    "landing descent speed, m/s") \
  X(land_touch_h,    0.04f,    0.0f,    0.2f,    "touchdown height, m") \
  X(blind_land_s,    2.0f,     0.3f,    10.0f,   "no pose this long: land, s") \
  X(blind_mode,      0.0f,     0.0f,    1.0f,    "while blind: 0 keep flying the plan, 1 hold the current point") \
  X(h_max,           2.0f,     0.3f,    4.0f,    "ceiling, m (land above)") \
  X(fence_xy,        1.6f,     0.2f,    5.0f,    "fence, m from the origin (land outside)") \
  X(tilt_kill_deg,   45.0f,    15.0f,   80.0f,   "motors off above this tilt") \
  X(stream_timeout,  0.3f,     0.05f,   2.0f,    "streamed setpoint older than this: hold, s") \
   \
  X(m_type,          0.0f,     0.0f,    2.0f,    "0 hover at slot, 1 circle wave, 2 line wave") \
  X(m_cx,            0.0f,     -5.0f,   5.0f,    "centre x, m") \
  X(m_cy,            0.0f,     -5.0f,   5.0f,    "centre y, m") \
  X(m_h,             1.0f,     0.1f,    3.0f,    "base height, m") \
  X(m_r,             0.5f,     0.0f,    3.0f,    "circle radius, m") \
  X(m_slot,          0.0f,     -7.0f,   7.0f,    "circle: slot angle at start, rad; line: offset along the line, m") \
  X(m_dir,           1.0f,     -1.0f,   1.0f,    "circle direction: +1 ccw, -1 cw") \
  X(m_speed,         0.08f,    0.0f,    1.0f,    "circle tangential speed, m/s") \
  X(m_ramp_v,        4.0f,     0.0f,    30.0f,   "circle speed ramp in/out, s") \
  X(m_dur,           0.0f,     0.0f,    600.0f,  "circle: laps; line/hover: duration of the wave, s") \
  X(m_az,            0.12f,    0.0f,    0.5f,    "height wave amplitude, m") \
  X(m_f,             0.14f,    0.0f,    2.0f,    "wave frequency, Hz") \
  X(m_wphase,        0.0f,     -7.0f,   7.0f,    "this drone's wave phase, rad") \
  X(m_ramp_w,        4.0f,     0.0f,    30.0f,   "wave amplitude fade in/out, s") \
  X(m_alat,          0.0f,     0.0f,    0.5f,    "line: sideways wave amplitude, m") \
  X(m_psi,           0.0f,     -7.0f,   7.0f,    "line direction, rad from +x") \
  X(m_t_move,        6.0f,     1.0f,    60.0f,   "time to move from the hold point to the slot before the start, s") \
  X(m_id,            0.0f,     0.0f,    255.0f,  "drone id this mission is for (checked against the frames)") \
  X(to_xy_lim,       120.0f,   0.0f,    300.0f,  "roll/pitch limit during the take-off ramp, RC") \
  X(trim_pitch,      0.0f,     -150.0f, 150.0f,  "pitch stick trim, RC (body; the drone's hover stick, preloaded)") \
  X(trim_roll,       0.0f,     -150.0f, 150.0f,  "roll stick trim, RC (body)") \
  X(to_climb_fast_v, 0.3f,     0.05f,   1.0f,    "climb speed until to_fast_until (out of ground effect), m/s") \
  X(to_fast_until,   0.35f,    0.0f,    2.0f,    "height of the fast climb, m (0 = off)") \
   \
  X(to_liftoff_acc_g, 1.08f,   1.0f,    2.0f,    "IMU lift-off: body-z acc above this x its floor reading, 3 samples running") \
  X(to_imu_hover_off, 15.0f,   0.0f,    100.0f,  "IMU lift-off: hover = ramp throttle minus this, RC") \
  X(to_slew,         600.0f,   50.0f,   5000.0f, "throttle slew limit after lift-off, RC/s") \
  X(to_hold_s,       1.5f,     0.0f,    10.0f,   "hold at the top before the hover is re-centred on the throttle used, s") \
  X(to_ceiling_over, 0.4f,     0.1f,    2.0f,    "land when this far above the reference height, m") \
  X(to_max_s,        30.0f,    5.0f,    120.0f,  "take-off (ramp + climb) longer than this: land, s") \
  X(yh_on,           1.0f,     0.0f,    1.0f,    "camera heading hold on the yaw stick (controller.yaw_hold)") \
  X(yh_sign,         1.0f,     -1.0f,   1.0f,    "yaw stick + = camera tag yaw +") \
  X(yh_kp,           2.5f,     0.0f,    20.0f,   "RC per deg of heading error") \
  X(yh_ki,           1.0f,     0.0f,    20.0f,   "RC per deg s") \
  X(yh_i_max,        120.0f,   0.0f,    400.0f,  "integral limit, RC") \
  X(yh_max,          200.0f,   0.0f,    500.0f,  "yaw stick offset limit, RC") \
  X(yh_db,           1.0f,     0.0f,    10.0f,   "heading deadband, deg") \
  X(yh_fresh_s,      0.3f,     0.05f,   2.0f,    "camera yaw older than this: no yaw stick, s") \
   \
  X(u_lpf_hz,        0.0f,     0.0f,    50.0f,   "roll / pitch stick low-pass, Hz (0 = off)") \
  X(thr_lpf_hz,      0.0f,     0.0f,    50.0f,   "throttle low-pass, Hz (0 = off)") \
  X(yh_lpf_hz,       0.0f,     0.0f,    50.0f,   "yaw stick (heading hold) low-pass, Hz (0 = off)") \
   \
  X(yh_thr_band,     150.0f,   0.0f,    600.0f,  "heading hold fades to 0 over this band below z_thr_max, RC (0 = off)") \
  X(yh_h_drop,       0.05f,    0.0f,    1.0f,    "heading hold off while this far below the height reference, m (0 = off)") \
   \
  X(to_bumpless,     0.0f,     0.0f,    1.0f,    "lift-off hand-over from the estimate: climb reference starts at the estimated height AND climb rate, hover = throttle - measured vertical acceleration / k_z") \
  X(to_ref_lead,     0.0f,     0.0f,    1.0f,    "climb: the height reference may lead the estimate by at most this, m (0 = off); a drone that sinks back is waited for") \
  X(kf_ramp_free,    0.0f,     0.0f,    1.0f,    "take-off ramp: 1 = the height filter keeps running (process noise + measured vibration, floor constraint) and lift-off is taken from the estimate; 0 = the old hold (height frozen, climb rate 0)") \
   \
  X(yaw_est,         0.0f,     0.0f,    1.0f,    "1 = heading from the onboard heading filter (gyro at 100 Hz + camera yaw at capture time) for the x/y frame and the heading hold") \
  X(kf_yaw_sig_g,    0.02f,    0.0005f, 1.0f,    "gyro z rate noise, rad/s/sqrt(Hz)") \
  X(kf_yaw_sig_bg,   0.002f,   0.0f,    0.5f,    "gyro z bias random walk, rad/s/sqrt(s)") \
  X(kf_cam_sig_yaw,  0.01f,    0.0005f, 0.5f,    "camera yaw noise, rad") \
  X(m_yaw_mode,      0.0f,     0.0f,    2.0f,    "mission heading reference: 0 hold, 1 sine sweep, 2 steps (+-m_yaw_amp, period m_yaw_period)") \
  X(m_yaw_amp,       0.0f,     0.0f,    3.2f,    "mission heading amplitude, rad") \
  X(m_yaw_period,    10.0f,    1.0f,    120.0f,  "mission heading period, s") \
  X(yh_k,            0.152f,   0.01f,   2.0f,    "yaw plant: heading rate per yaw-stick unit, deg/s (stock: (rate+20)/32 / 4.1; identified in flight)") \
  X(yh_bw,           0.0f,     0.0f,    10.0f,   "heading-hold bandwidth, rad/s: kp = bw / yh_k, ki = bw^2 / (4 yh_k) (0 = use yh_kp / yh_ki)") \
  X(yh_ff,           0.0f,     0.0f,    1.0f,    "1 = feed the heading reference rate forward: stick += rate / yh_k") \
  X(mix_lift_first,  0.0f,     0.0f,    2.0f,    "yaw gets only the motor headroom left after throttle, roll and pitch: 1 = while lift is being lost, 2 = always while elq flies") \
   \
  X(kf_adapt,        0.0f,     0.0f,    1.0f,    "1 = scale the x/y and height process noise from the filter's own running NIS (target 1, never below the identified noise)") \
  X(kf_adapt_rate,   0.03f,    0.001f,  0.5f,    "adaptation step per pose (log scale per unit NIS error)") \
  X(kf_gyro_lsb,     16.4f,    1.0f,    300.0f,  "gyro counts per deg/s for the heading filter (ICM-20948 at +-2000 dps: 16.4; drone1 23 Nov measured 15.8 against the camera)") \
  X(yh_slip,         1.0f,     0.0f,    1.0f,    "heading hold: beyond this share of the error that saturates the stick (yh_max / kp, < 170 deg) the reference follows the drone: never a sign flip at 180 deg; 0 = off") \
  X(mix_yaw_rel_s,   0.5f,     0.0f,    5.0f,    "lift-first mixer: the yaw share drops at once when headroom shrinks and recovers over this time (no pulsing with roll / pitch); 0 = raw") \
  X(u_slew,          0.0f,     0.0f,    5000.0f, "roll/pitch stick rate limit, RC/s (after the low-pass, seen by the LQR model): caps the tilt rate (1 RC ~ 0.056 deg); 0 = off")

typedef enum {
#define ELQ_X_ENUM(n, d, lo, hi, h) P_##n,
  ELQ_PARAM_LIST(ELQ_X_ENUM)
#undef ELQ_X_ENUM
  ELQ_PARAM_COUNT
} elq_param_e;

#endif
