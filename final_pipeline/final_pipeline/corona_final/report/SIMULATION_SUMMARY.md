# Simulation results — summary against the Drona final-evaluation criteria

All results in this file are **SIMULATION** results (guidelines: simulation and physical results are kept separate).
Physical single-drone flights of 27 Nov are in `logs/circle_wave_20261127/`.

**Simulator.** Gazebo Fortress + 4 Pluto models; each drone runs the **stock MagisV2 3.9.1 firmware in SITL** and a
Python port of the onboard estimator + LQR (`sim/ros/pluto_control/elq_sim.py`, same maths as `control/firmware/src/elq.c`),
flown by the **same mission runner, parameters and commands as the real drones** (`swarm/elq_swarm.py`,
`config/params/params_d3_final.yaml`). Camera: modelled overhead camera (Gazebo truth + 0.3 mm x/y, 0.5 mm height noise,
60 Hz, 20 ± 3 ms latency) unless stated. Sources: `logs/sim2real/results/`, `logs/sim2real/conflict_guard_20261204/`,
`logs/verification_20261204/`, `report/gcs_stress_20261204.json`.

## Mission parameters (both tasks, 4 drones)

| | Task 1: line + travelling wave | Task 2: circle + synchronized Z oscillation |
|---|---|---|
| Formation | straight line, 0.5 m spacing, at 1.0 m | circle r 0.4 m, drones a quarter lap apart, at 1.0 m |
| Motion | wave ±12 cm at 0.14 Hz, 90° phase step per drone, 40 s | 0.08 m/s, one lap; Z wave ±12 cm, 5 waves per lap (0.159 Hz) |
| Start | one shared start time T0, echoed by every drone | same |
| Pre-flight checks | closest planned approach ≥ 0.45 m, camera view, slot moves | same |

## Results by evaluation criterion

### Physical swarm execution & formation accuracy (40 %) — simulated execution

| Criterion | Metric | Result |
|---|---|---|
| Four-drone line formation | x/y error RMS (max) | **0.22–0.28 cm** (≤ 0.55 cm) |
| | Line straightness RMS | **0.20 cm** |
| Travelling wave along the line | amplitude flown / planned | **0.99** |
| | height error RMS (max) | **0.20–0.23 cm** (≤ 0.61 cm) |
| Four-drone circular formation | radius error RMS | **0.11 cm** |
| | angular (quarter-lap) spacing error RMS | **0.09°** |
| Synchronized Z oscillation | amplitude flown / planned; height error RMS | **0.99; 0.24–0.25 cm** |
| Formation spacing | neighbour spacing error RMS: line / circle | **0.25 / 0.19 cm** |
| Trajectory accuracy (ground truth) | true trajectory error RMS: line / circle | **0.29–0.34 / 0.42–0.51 cm** |

### Localization accuracy & drift correction (20 %)

| Criterion | Metric | Result |
|---|---|---|
| X, Y, Z estimation | onboard estimate vs ground truth RMS: x/y, z | **0.02–0.07 cm, 0.09–0.21 cm** |
| Positional drift | drift of (estimate − truth) | **≤ 0.02 cm/min x/y, ≤ 0.15 cm/min z** |
| Delay compensation | camera pose age p50 / p95, fused at its capture time | 42–51 / 59–70 ms |
| Tracking while moving | x/y error RMS on the circle | **0.25–0.29 cm** |
| Correct drone-ID association | each pose routed to its drone by marker ID | all 4 drones, every run |
| Tracking interruptions | camera blackout 0.6 s / 3.0 s | 0.6 s: flew through, no fault. 3.0 s: blind failsafe after 2 s, controlled landing, other three finished |

### Synchronization & trajectory execution (15 %)

| Criterion | Metric | Result |
|---|---|---|
| Synchronized movement | shared T0 echoed by all 4 drones | **yes, every run** |
| | height-error spread across drones RMS: line / circle | **0.19 / 0.24 cm** |
| Accurate trajectories | trajectory error RMS (estimate): line / circle | **0.29–0.36 / 0.36–0.38 cm** |
| Wave propagation | wave timing vs plan | **< 200 ms** (log resolution) |
| Smooth movement | stick activity RMS: line / circle | 2.9–3.0 / 4.0–4.4 RC |

### Safety mechanisms & fault handling (10 %)

| Test | What happened | Result |
|---|---|---|
| Minimum separation, nominal line / circle | ground truth, whole flight (planned 0.50 / 0.57 m) | **0.47 / 0.40 m** |
| Pre-flight collision checking | formation + moves to the slots checked before arming | passed in every run |
| Communication loss (drone3 link cut) | detected after 1.0 s, only drone3 landed, the other three flew on | **min separation 0.243 m** (floor 0.15 m) |
| Camera blackout (3 s) | onboard camera-loss failsafe landed the drone; others continued | **min separation 0.453 m** |
| Communication + stall fault run | swarm kept spacing, all drones down safely at the end | **min separation 0.443 m** |
| Drone stalls 8 s on the circle (conflict guard ON) | the swarm waited (synchronised clocks); nobody landed; all 4 finished | **min separation 0.357 m** |
| Drone pushed 0.35 m into a neighbour (conflict guard ON) | neighbours moved clear; the pushed drone landed after they were clear; 3 finished | **min separation 0.168 m** |
| Offline fault matrix: 42 cases (line + circle, each drone: none / 8 s stall / push x / push y / 30 % fast / sluggish) | conflict guard ON | **42 / 42 floor held (worst 0.154 m), 42 / 42 finished** |
| Safe landing | drones landed, line / circle | **4/4 and 4/4**, 0 % time at the throttle ceiling |

### Simulation, algorithm development & validation (10 %)

| Item | Result |
|---|---|
| Both tasks simulated with 4 drones, same commands as the real flights | yes (Task 1 and Task 2) |
| Replicas of the 27 Nov hardware runs (final parameters) | line wave min separation 0.47 m, circle 0.40 m (`logs/sim2real/results/metrics_table.md`), all drones completed |
| Automated tests (onboard code, conflict guard, GCS, stress, slots) | **120 passed** |
| GCS stress: 300 API requests | **0 errors**, p95 392 ms |

### Software architecture, scalability & documentation (5 %)

| Item | Result |
|---|---|
| Configured by drone count | planner + pre-flight checks pass for **4, 6, 8 and 10 drones**, line and circle (dry runs) |
| Modular layout | `swarm/` (planning, runner, conflict guard), `control/` (firmware, links), `localization/` (Shape Cam), `safety/`, `monitoring/` (GCS), `sim/` |
| Documentation | `README.md`, `safety/README.md`, `sim/README.md` |

## Sim-to-real

The same firmware loop, parameters, runner and commands fly in simulation and on the drones; the simulation is more
accurate (better camera, no air disturbance). Metrics for every simulated flight and the real single-drone circle:
`logs/sim2real/results/metrics_table.md`.
