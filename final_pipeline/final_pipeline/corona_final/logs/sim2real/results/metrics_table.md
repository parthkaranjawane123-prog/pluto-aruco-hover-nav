
### SIM 4-drone line wave

`logs/final_line_wave`, window tau 0:40 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.27 | 0.23 | 0.36 | 0.62 | 0.34 | 0.02 | 0.11 | 0.99 | 0.00 | 44.00 | 0.00 | 2.76 | 3.04 | 0 | – | yes |
| drone2 | 0.26 | 0.20 | 0.33 | 0.61 | 0.32 | 0.02 | 0.11 | 0.99 | 0.00 | 47.00 | 0.00 | 3.11 | 2.96 | 0 | – | yes |
| drone3 | 0.28 | 0.20 | 0.34 | 0.69 | 0.34 | 0.02 | 0.12 | 0.99 | 0.00 | 46.00 | 0.00 | 3.33 | 2.93 | 0 | – | yes |
| drone4 | 0.22 | 0.20 | 0.29 | 0.53 | 0.29 | 0.02 | 0.11 | 0.99 | 0.00 | 47.00 | 0.00 | 3.71 | 2.94 | 0 | – | yes |

swarm: min_separation_est_m 0.47, min_separation_mission_m 0.49, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.25, neighbour_spacing_err_max_cm 0.83, line_straightness_rms_cm 0.20, wave_lag_mean_ms 0.00, wave_lag_spread_ms 0.00, sync_height_err_spread_rms_cm 0.19, min_separation_true_m 0.47

### SIM 4-drone circle wave

`logs/final_circle4`, window tau 0:31.4 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.28 | 0.25 | 0.38 | 0.78 | 0.51 | 0.05 | 0.13 | 0.99 | 0.00 | 51.00 | 0.00 | 3.63 | 4.44 | 0 | – | yes |
| drone2 | 0.29 | 0.24 | 0.38 | 0.66 | 0.43 | 0.06 | 0.12 | 0.99 | 0.00 | 42.00 | 0.00 | 3.64 | 4.21 | 0 | – | yes |
| drone3 | 0.27 | 0.25 | 0.37 | 0.85 | 0.49 | 0.05 | 0.12 | 0.99 | 0.00 | 47.00 | 0.00 | 4.54 | 4.01 | 0 | – | yes |
| drone4 | 0.25 | 0.25 | 0.36 | 0.73 | 0.42 | 0.07 | 0.11 | 0.99 | 0.00 | 46.00 | 0.00 | 3.54 | 4.20 | 0 | – | yes |

swarm: min_separation_est_m 0.40, min_separation_mission_m 0.56, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.19, neighbour_spacing_err_max_cm 0.54, circle_radius_err_rms_cm 0.11, circle_angular_spacing_err_rms_deg 0.09, wave_lag_mean_ms 0.00, wave_lag_spread_ms 0.00, sync_height_err_spread_rms_cm 0.24, min_separation_true_m 0.40

### SIM hover line (4 drones)

`logs/hover_line`, window tau 2:15 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.31 | 0.06 | 0.32 | 0.58 | 0.34 | 0.04 | 0.12 | – | – | 42.00 | 0.00 | 4.12 | 3.03 | 0 | – | yes |
| drone2 | 0.32 | 0.06 | 0.32 | 0.44 | 0.31 | 0.02 | 0.12 | – | – | 40.00 | 0.00 | 4.55 | 3.01 | 0 | – | yes |
| drone3 | 0.22 | 0.09 | 0.23 | 0.63 | 0.31 | 0.03 | 0.12 | – | – | 47.00 | 0.00 | 3.55 | 3.24 | 0 | – | yes |
| drone4 | 0.21 | 0.06 | 0.21 | 0.34 | 0.27 | 0.03 | 0.13 | – | – | 41.00 | 0.00 | 3.75 | 2.44 | 0 | – | yes |

swarm: min_separation_est_m 0.30, min_separation_mission_m 0.39, samples_below_0.30m 3, neighbour_spacing_err_rms_cm 0.24, neighbour_spacing_err_max_cm 0.63, line_straightness_rms_cm 0.19, sync_height_err_spread_rms_cm 0.06, min_separation_true_m 0.30

### SIM line + traveling Z wave along y (4 drones)

`logs/line_wave`, window tau 0:1e9 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.30 | 0.25 | 0.39 | 0.80 | 0.39 | 0.03 | 0.12 | 0.99 | 0.00 | 45.00 | 0.00 | 3.72 | 3.12 | 0 | – | yes |
| drone2 | 0.27 | 0.22 | 0.35 | 0.81 | 0.34 | 0.02 | 0.12 | 0.99 | 0.00 | 42.00 | 0.00 | 4.00 | 3.00 | 0 | – | yes |
| drone3 | 0.23 | 0.24 | 0.34 | 1.16 | 0.34 | 0.03 | 0.10 | 0.99 | 0.00 | 46.00 | 0.00 | 4.11 | 3.07 | 0 | – | yes |
| drone4 | 0.24 | 0.27 | 0.36 | 1.49 | 0.35 | 0.03 | 0.12 | 1.00 | 0.00 | 48.00 | 0.00 | 3.15 | 3.05 | 0 | – | yes |

swarm: min_separation_est_m 0.30, min_separation_mission_m 0.39, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.27, neighbour_spacing_err_max_cm 0.74, line_straightness_rms_cm 0.20, wave_lag_mean_ms 0.00, wave_lag_spread_ms 0.00, sync_height_err_spread_rms_cm 0.23, min_separation_true_m 0.30

### SIM circle r 0.5 m + Z wave (4 drones)

`logs/circle_wave`, window tau 0:1e9 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.27 | 0.21 | 0.34 | 0.78 | 0.35 | 0.06 | 0.12 | 0.99 | 0.00 | 44.00 | 0.00 | 3.03 | 4.07 | 0 | – | yes |
| drone2 | 0.27 | 0.21 | 0.34 | 0.76 | 0.35 | 0.05 | 0.09 | 0.99 | 0.00 | 45.00 | 0.00 | 2.38 | 4.01 | 0 | – | yes |
| drone3 | 0.27 | 0.21 | 0.34 | 0.71 | 0.35 | 0.04 | 0.10 | 0.99 | 0.00 | 42.00 | 0.00 | 5.17 | 4.08 | 0 | – | yes |
| drone4 | 0.26 | 0.20 | 0.33 | 0.63 | 0.32 | 0.05 | 0.11 | 0.99 | 0.00 | 52.00 | 0.00 | 3.53 | 3.90 | 0 | – | yes |

swarm: min_separation_est_m 0.46, min_separation_mission_m 0.70, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.24, neighbour_spacing_err_max_cm 0.62, circle_radius_err_rms_cm 0.16, circle_angular_spacing_err_rms_deg 0.09, wave_lag_mean_ms 0.00, wave_lag_spread_ms 0.00, sync_height_err_spread_rms_cm 0.19, min_separation_true_m 0.46

### REAL circle r 0.5 m + Z wave 23 Nov 04:41 (drone4 alone)

`real_logs/circle_drone4_0441`, window tau 0:1e9 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone4 | 1.06 | 0.63 | 1.23 | 2.94 | – | – | – | 1.01 | 0.00 | 158.00 | 0.00 | 8.80 | 20.72 | – | – | yes |

### SIM line wave + injected pose blackouts

`logs/line_wave_faults`, window tau 0:1e9 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.26 | 0.32 | 0.41 | 1.37 | 0.40 | 0.03 | 0.12 | 0.99 | 0.00 | 43.00 | 0.00 | 2.81 | 3.03 | 0 | – | yes |
| drone2 | 0.24 | 0.29 | 0.37 | 1.31 | 0.38 | 0.02 | 0.10 | 1.00 | 0.00 | 43.00 | 0.00 | 3.01 | 2.94 | 1 | – | yes |
| drone3 | 0.27 | 0.21 | 0.34 | 0.61 | 0.47 | 0.04 | 0.21 | 1.00 | 0.00 | 46.00 | 0.00 | 3.74 | 3.25 | 1 | blind | yes |
| drone4 | 0.25 | 0.22 | 0.33 | 0.99 | 0.35 | 0.03 | 0.12 | 1.00 | 0.00 | 50.00 | 0.00 | 3.96 | 2.99 | 0 | – | yes |

swarm: min_separation_est_m 0.30, min_separation_mission_m 0.39, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.22, neighbour_spacing_err_max_cm 0.70, line_straightness_rms_cm 0.20, wave_lag_mean_ms 0.00, wave_lag_spread_ms 0.00, sync_height_err_spread_rms_cm 0.22, min_separation_true_m 0.30

### SIM hover line, BEFORE camera fix (old 1280x720 camera at 4 m)

`logs/hover_line_oldcam`, window tau 2:15 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.41 | 2.12 | 2.16 | 5.34 | 3.31 | 1.73 | 2.38 | – | – | 144.00 | 0.00 | 4.34 | 10.86 | 0 | – | yes |
| drone2 | 0.21 | 2.63 | 2.63 | 6.42 | 7.43 | 1.32 | 7.65 | – | – | 138.00 | 0.00 | 6.41 | 5.76 | 0 | – | yes |
| drone3 | 0.38 | 2.04 | 2.08 | 5.13 | 3.43 | 1.99 | 2.40 | – | – | 141.00 | 0.00 | 4.38 | 11.78 | 0 | – | yes |
| drone4 | 0.21 | 2.63 | 2.64 | 5.61 | 7.62 | 0.72 | 7.64 | – | – | 139.00 | 0.00 | 5.46 | 4.96 | 0 | – | yes |

swarm: min_separation_est_m 0.30, min_separation_mission_m 0.39, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.37, neighbour_spacing_err_max_cm 1.09, line_straightness_rms_cm 0.15, sync_height_err_spread_rms_cm 1.82, min_separation_true_m 0.29

### SIM hover line, phone camera but no scale calibration

`logs/hover_line_phonecam_nocal`, window tau 2:15 s

| drone | x/y RMS cm | h RMS cm | traj err RMS cm | traj err max cm | TRUE traj err RMS cm | loc x/y RMS cm | loc h RMS cm | wave amp ratio | wave lag ms | pose age p50 ms | thr @1900 % | worst drop cm | stick RMS RC | pose gaps >250ms | faults | landed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| drone1 | 0.55 | 1.89 | 1.97 | 4.56 | 6.13 | 0.52 | 5.85 | – | – | 145.00 | 0.00 | 5.14 | 23.33 | 0 | – | yes |
| drone2 | 0.24 | 1.22 | 1.24 | 3.22 | 6.39 | 0.53 | 6.17 | – | – | 140.50 | 0.00 | 4.87 | 4.88 | 0 | – | yes |
| drone3 | 0.87 | 1.45 | 1.69 | 3.94 | 6.57 | 0.77 | 6.29 | – | – | 143.00 | 0.00 | 5.48 | 41.31 | 0 | – | yes |
| drone4 | 0.30 | 0.99 | 1.04 | 2.51 | 6.59 | 0.27 | 6.33 | – | – | 146.00 | 0.00 | 9.21 | 3.59 | 1 | – | yes |

swarm: min_separation_est_m 0.31, min_separation_mission_m 0.38, samples_below_0.30m 0, neighbour_spacing_err_rms_cm 0.49, neighbour_spacing_err_max_cm 1.94, line_straightness_rms_cm 0.22, sync_height_err_spread_rms_cm 1.10, min_separation_true_m 0.30
