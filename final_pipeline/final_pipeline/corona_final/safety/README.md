# safety/ - collision, separation, boundary, pre-flight validation, link and localization loss

The checks run in three layers. Each lives in the code named here (indexed, not copied, so this list cannot drift
from the code that flies).

## 1. Pre-flight validation (PC, before any motor starts) - `swarm/elq_swarm.py`

| Check | Where |
|---|---|
| planned formation: closest approach of any two drones over the whole mission >= `--min-sep` (0.5 m) | `plan()`, `swarm/elq_mission.py: min_separation()` |
| every planned point inside the camera view / arena at its height | `plan()` (`CAM_X_LIM`, `CAM_Y_LIM`) |
| take-off spots >= `--min-sep` apart and inside the camera view | `main()`: "refusing to fly: two drones only ... apart", "take-off spot outside the camera view" |
| moves to the formation slots never bring two drones closer than `--min-sep` | `swarm/elq_mission.py: assign_slots()` |
| every link alive, round trip < `--max-rtt` (150 ms), parameters read back with matching checksum | `main()`, `control/elq_link.py` |
| any failure: the runner refuses to fly (only an explicit `--force` overrides) | `sys.exit('refusing to fly: ...')` |

## In flight, on the PC - inter-drone distance: the conflict guard (`swarm/sep_guard.py`, switch in the GCS)

The one failsafe with an on/off switch (GCS Start configuration -> Failsafes; runners: `--sep-guard on|off`). It is
the team's conflict guard (`swarm/conflict_guard.py`, ported unchanged from `failsafes_simulation`, its 51 tests
in `sim/tests/test_conflict_guard.py`). With the switch ON the laptop flies the mission: every drone gets its own
trajectory clock and its setpoints are streamed to it (firmware STREAM mode, `/droneN/elq/setpoint`); the guard
- slows, waits or backs a drone up along its own path, or steps it sideways, to keep every pair apart;
- holds the drones not involved while a conflict is solved (no chain reaction);
- keeps all clocks synchronised (nobody more than `sync_tol_s` ahead of the slowest), so spacing holds and everyone
  finishes together; when the conflict is solved the drones simply carry on;
- lands a drone only if nothing else can solve a conflict;
- a drone that falls behind its path (a stall) has its clock stopped until it catches up; one pushed off its path
  gets its neighbours moving out of its way; inside a real conflict the guard decides as above.
GCS Hover stops every clock, Resume runs them on. If the stream stops, the firmware holds on its own (`stream_timeout`).
With the switch OFF the drones fly the mission onboard as before; distances are only logged (`SEP_GUARD summary`).

No distance is fixed in code: the floor is the minimum spacing (`config/gcs/fleet.yaml` `gcs.mission_rules.
min_spacing_m`), the conflict / clear / stop / plan distances sit between it and the mission's closest planned approach in
the proportions of the guard's agreed values; braking from the drones' flight parameters; camera box and heights from
the GCS arena (`sep_guard.guard_config`). Same runner code on Live and in Gazebo (`sim/sim2real`).

## 2. In flight, onboard (100 Hz, independent of Wi-Fi) - `control/firmware/src/elq.c`

| Fault (`elq.h`) | Trigger (each one: controlled landing) |
|---|---|
| `ELQ_FAULT_FENCE` | position outside the arena fence (boundary monitoring) |
| `ELQ_FAULT_CEILING` | above the height limit |
| `ELQ_FAULT_BLIND`, `ELQ_FAULT_STALE` | no camera pose / poses too old (localization loss) |
| `ELQ_FAULT_TILT` | tilt beyond the limit |
| `ELQ_FAULT_RAMP` | take-off does not lift off |
| `ELQ_FAULT_BATTERY` | battery below the limit |
| `stream_timeout` | communication failure: hold, then land |

Limits: `config/params/params_d3_final.yaml`.

## 3. In flight, PC side

| Check | Where |
|---|---|
| live inter-drone distance, warn 0.50 m / critical 0.30 m, drawn in the GUI 3D view | `monitoring/gcs/backend/app/services/state.py`, `config/gcs/thresholds.yaml`, `monitoring/gcs/frontend/src/visualizations/Scene3D.jsx` |
| Wi-Fi / telemetry lost, camera track lost, deviation from the planned trajectory | `monitoring/gcs/backend/app/services/state.py` |
| Ctrl-C / GUI Emergency land: all drones land; a second one: motors off | `swarm/elq_swarm.py: on_int()`, GUI |
| a drone that faults leaves the mission and lands; the others continue | `swarm/elq_swarm.py` |
