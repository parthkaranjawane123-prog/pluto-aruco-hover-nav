# sim2real: the 4-drone onboard-ELQ configuration in Gazebo, with rubric metrics

The simulated drones run the **same configuration as the real swarm** on the `4-drones` build (23 Nov 2026):

| | Real drones | This simulation |
|---|---|---|
| Flight firmware | stock MagisV2 3.9.1 + elq (`elq_0441_y2l`) | stock MagisV2 3.9.1 SITL (`sim/ros/magis_sitl/firmware/MagisV2_391`) |
| Estimator + LQR | `elq.c` on the STM32, 100 Hz | `sim/ros/pluto_control/elq_sim.py` (Python port of `elq.c`), 100 Hz, **firmware x/y law** (`xy_law_fw=1`) |
| Parameters | `params_0441.yaml` | the same file (`real_config/params_0441.yaml`) |
| Mission runner | `swarm/elq_swarm.py` | the same file: the repository's runner (with the distance failsafe) |
| Link | `host/elq_link.py` (Wi-Fi, MSP) | `elq_sitl_link.py`: same ROS topics, same status JSON, same CSV columns |
| Camera | phone, 1080x1920, f 1460 px, 3.06 m up, ~113 ms | Gazebo camera with the same geometry, + the phone's measured latency |

## GCS camera profile

The GCS defaults to the **synthetic** camera used by the best recorded runs in
`logs/sim2real/results/metrics_table.md`: 60 Hz, 20 +/- 3 ms latency, 0.3 mm XY noise,
0.5 mm height noise. GCS launch uses the current `config/params/params_d3_final.yaml`
and the operator's mission settings. Select `gcs.gazebo.camera_model: render` in
`config/gcs/fleet.yaml` to restore the standard camera/AprilTag pipeline.

## Run

```bash
./build.sh   # once ( magis_sitl builds both firmwares; these scripts launch the stock 3.9.1 one, firmware:=391 )
sim/sim2real/run_mission.sh hover_line -- drone1,drone4,drone2,drone3 --formation hover --psi 90 --spacing 0.4 \
    --min-sep 0.4 --height 1.0 --hold 15 --stagger --takeoff-order drone3,drone2,drone1,drone4 --force
sim/sim2real/run_all.sh          # line + traveling Z wave, circle + Z wave, fault injection
PYTHONNOUSERSITE=1 python3 sim/sim2real/summarize.py   # metrics + plots for every flight
```

Watch it live (Gazebo 3D window + live error graphs; windows stay open `KEEP_S` s after landing):

```bash
GUI=1 LIVE=1 KEEP_S=180 sim/sim2real/run_mission.sh circle_live -- drone3,drone2,drone1,drone4 --formation circle \
    --radius 0.5 --height 1.0 --speed 0.08 --laps 1 --amp 0.12 --freq 0.14 --slot0 45 --stagger \
    --takeoff-order drone3,drone2,drone1,drone4 --force
```

The script renders Gazebo on the NVIDIA GPU (PRIME offload variables). Without that, on this laptop the camera and the
3D window render on the CPU, the firmware SITL is starved, its attitude loop oscillates, and drones fall (a sim
artifact, not physics).

`PYTHONNOUSERSITE=1` is set by the scripts: the user-site numpy 2 breaks the system scipy.

## Logs (per flight, `logs/sim2real/logs/<run>/` at the repository root)

- `<stamp>_droneN_elq.csv`: status at 5 Hz, **the same columns as the real drones' logs** (estimate, reference, sticks, pose age, faults)
- `<stamp>_droneN_fc.csv`: MSP attitude / raw IMU / motors at 10 Hz (same as the real drones)
- `<stamp>_droneN_gt.csv`: **sim only**, 50 Hz Gazebo ground truth vs estimate vs reference (true trajectory error, localization error)
- `fly.txt` (runner output), `link_droneN.txt`, `plots/errors.png`, `plots/trajectory.png`

Real log for comparison (`logs/sim2real/real_logs/`): `real_logs/circle_drone4_0441` (the `params_0441` circle, one drone).

## Metrics (`metrics.py`, works on sim and real logs)

| Rubric row | Metrics |
|---|---|
| Formation accuracy | slot error x/y and height RMS/max, neighbour spacing error, line straightness, circle radius and angular-spacing error |
| Trajectory error | 3D \|position - planned point\| at each instant, RMS / p95 / max; sim adds the **true** trajectory error (ground truth vs plan) |
| Localization and drift | estimate vs ground truth RMS (sim), drift slope, pose age, tracking interruptions (> 250 ms), blind events (> 500 ms) |
| Synchronization and wave | wave amplitude ratio, lag vs plan (5 Hz logs: 200 ms resolution), lag spread, height-error spread across drones |
| Smoothness | stick activity RMS, stick step p95, acceleration RMS |
| Safety | min inter-drone distance (truth in the sim), samples below 0.30 m, faults, landed, worst drop, throttle at the 1900 ceiling |

All results (`logs/sim2real/results/`): `results/metrics_table.md`, `results/metrics_all.json`.

## Results (simulation, 2 Dec 2026)

Full tables: `logs/sim2real/results/metrics_table.md`.

| Flight (4 drones, Gazebo) | x/y RMS (estimate) | height RMS | trajectory error RMS (max) | true trajectory error RMS |
|---|---|---|---|---|
| line wave | 0.22-0.28 cm | 0.20-0.23 cm | 0.29-0.36 (0.7) cm | 0.29-0.34 cm |
| circle wave | 0.25-0.29 cm | 0.24-0.25 cm | 0.36-0.38 (0.8) cm | 0.42-0.51 cm |
| hover line | 0.21-0.32 cm | 0.06-0.09 cm | 0.21-0.32 (0.6) cm | 0.27-0.34 cm |
| line + traveling Z wave | 0.23-0.30 cm | 0.22-0.27 cm | 0.34-0.39 (1.5) cm | 0.34-0.39 cm |
| circle r 0.5 m + Z wave | 0.26-0.27 cm | 0.20-0.21 cm | 0.33-0.34 (0.8) cm | 0.32-0.35 cm |
| line wave + pose blackouts | 0.24-0.27 cm | 0.21-0.32 cm | 0.33-0.41 (1.4) cm | 0.35-0.47 cm |

Real single drone for reference (`real_logs/circle_drone4_0441`, circle r 0.5 m + Z wave): x/y 1.06 cm, height 0.63 cm,
trajectory error 1.23 (2.9) cm.

Fault run: drone2 lost poses for 0.6 s and flew on; drone3 lost them for 3 s, raised the onboard `blind` fault after 2 s
and landed; the others finished. Every drone landed.

Keep the machine otherwise idle while a mission runs: Gazebo rendering on the CPU or another heavy process starves
the firmware SITL, whose attitude loop then oscillates (a compute artifact, not physics).

## GCS Gazebo: simulated time

The GCS Gazebo launch (`sim/ros/pluto_swarm/launch/gcs.launch.py`) sets `ELQ_SIM_TIME=1`. The links
(`elq_sitl_link.py`), the mission runner (`elq_swarm_gcs.py`) and the distance failsafe (`swarm/sep_guard.py`) then
take their time from Gazebo's `/clock` (`swarm/simclock.py`), as the firmware SITL already does. With many drones Gazebo
runs slower than real time; on sim time the controller, mission clock and timeouts slow down with it, so 8-10 drones fly
the same mission as 4. Log `t` columns are sim seconds; the runner prints `GCS_TIMER` in wall time and `GCS_TIMER_SIM`
in sim time. For 8-10 drones the launch spawns two rings (0.52 m and 0.22 m) that fit inside the GCS arena.
Live drones, the CLI runner and the GCS built-in simulator do not set `ELQ_SIM_TIME` and keep the wall clock.

## The sim-to-real gap (kept on purpose)

Modelled from the real system: firmware, parameters, runner, camera geometry, the phone's camera latency
(76.8 ms + Gamma(27.1, 1.318) ms), 30 Hz pose forwarding. **Not modelled**, so the sim is cleaner than the drones:
no propeller wash between neighbours, no per-drone yaw-torque imbalance, no Wi-Fi stalls, no battery sag, calm air;
the sim drones do not fuse the barometer and do not learn the FC heading offset (`kf_use_baro`, `yaw_k` off).

Where the sim is *worse*: its AprilTag height. The phone's camera geometry (`pluto_world.sdf`) and a calibration
against ground truth in `elq_sitl_link.py` (depth scale 1.047, lateral scale 1.012, off-axis height scale
1 + 0.015 + 0.045 r^2) fix the old camera's 2-7 cm height bias; the sim's height is still noisier than the real Shape Cam's.

Layout: code here; flight logs, the real single-drone log and results in `logs/sim2real/`.
