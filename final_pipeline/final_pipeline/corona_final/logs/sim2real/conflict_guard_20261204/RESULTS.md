# Conflict guard + failsafes in Gazebo (4 Dec 2026) - SIMULATION results

All runs: `sim/sim2real` (Gazebo + 4 x stock MagisV2 3.9.1 SITL, the onboard controller port `elq_sim.py`), flown by the
repository runners: `swarm/elq_swarm.py` (CLI) or `monitoring/gcs/backend/tools/elq_swarm_gcs.py` (the GCS's real-drone
runner, rows marked GCS). Failsafe ON = conflict guard (`swarm/conflict_guard.py` + `swarm/sep_guard.py`), drones in
STREAM mode on synchronised per-drone clocks. Floor (minimum spacing, `config/gcs/fleet.yaml`): **0.15 m**.
"True closest approach" = Gazebo ground truth, both drones airborne (> 0.3 m).

| Run | Fault injected | Failsafe | True closest approach | Outcome (4 drones) |
|---|---|---|---|---|
| `fin_circle_on` | none (circle r 0.4 m + Z wave) | ON | 0.454 m | 4 completed, no intervention |
| `fin_line_on` | none (line 0.4 m + Z wave) | ON | 0.297 m | 4 completed, no intervention |
| `fin_circle_off` | none | OFF (onboard mission) | 0.454 m | 4 completed |
| `fin_circle_stall_on` | drone2 stalls 8 s on the circle | ON | 0.357 m | **4 completed**: the swarm waited for drone2 (clock sync), nobody landed |
| `fin_gcs_circle_stall_on` (GCS) | same | ON | 0.374 m | **4 completed** |
| `r3_line_push_on` | drone2 pushed 0.35 m into its neighbour (cannot follow its path) | ON | **0.168 m** | drone2 landed (last resort, after its neighbours moved clear); 3 completed |
| `r3_circle_comm_cam_on` | drone3 link cut at 15 s + drone4 camera blackout 3 s | ON | 0.417 m | drone3 landed (communication loss, 1 s); drone4 rode out the blackout; 3 completed |
| `r3_gcs_circle_comm_cam_on` (GCS) | same | ON | 0.422 m | same |
| `v_sepguard_off` (reference) | drone2's reference walked 0.35 m into a neighbour | OFF | **0.045 m** | near-collision: what the guard prevents |

Files per run: `fly.txt` (runner output: guard / comm-loss events, `SEP_GUARD summary`), `link_droneN.txt`,
`<stamp>_droneN_elq.csv` (the drones' status, same columns as the real drones' logs), `<stamp>_droneN_gt_10hz.csv`
(Gazebo ground truth vs estimate vs reference, thinned from 50 Hz to 10 Hz).

## Offline fault matrix (`offline_fault_matrix.txt`)

`StreamedFlight` + guard against simple lagged drones, line and circle, each of the 4 drones in turn:
no fault / 8 s stall / pushed 0.35 m in x / in y / 30 % fast / sluggish (42 cases each way).

| | Floor held | Finished | Landings |
|---|---|---|---|
| Failsafe ON | 42 / 42 (worst 0.154 m) | 42 / 42 | 16, only drones pushed off their path |
| Failsafe OFF | 35 / 42 (down to 0.009 m) | - | - |

## What these runs found and what was fixed (in order)

1. False holds on planned moves -> limits from the closest planned approach including the moves to the slots.
2. Forced-landing guard replaced by the team's conflict guard (hold / slow / back up / step aside, swarm hold, clock sync).
3. Pushed drone looped step-aside -> return forever -> off-path detection, neighbours move out of the way, landing after
   10 s (`--sep-catchup`).
4. After a stall the setpoint was 0.8 m ahead -> onboard divergence fault -> a lagging drone's clock waits for it.
5. A landing drone descended beside / above its neighbour (downwash) -> it holds until its neighbours are clear.
6. It held its measured position (moved a biased drone again) -> it holds its last commanded setpoint.
7. Communication loss (the team's spec): no status for 1 s -> only that drone lands, the swarm continues.

Limits: simulation only. On real drones the failsafe-ON mode (laptop-streamed setpoints, firmware STREAM) is new and
depends on a steady Wi-Fi link (the firmware holds after 0.3 s without setpoints): test it carefully first.
