# Failsafes: what is implemented and how it behaves in Gazebo

Setup: Gazebo with 4 MagisV2 3.9.1 SITL drones running the onboard controller, flown by the same runner as the
real drones (`swarm/elq_swarm.py`). The minimum spacing (floor) is **0.15 m**, taken from `config/gcs/fleet.yaml`.
The figures are plotted from Gazebo ground truth in `logs/sim2real/conflict_guard_20261204/`.
Each figure shows a top view of the paths on the left and the closest 3D distance between any two airborne drones over time on the right.

## On the drone (firmware `elq.c`, always active)
- **Geofence and ceiling:** the drone lands if it leaves the arena box or goes above the height limit.
- **Camera loss (blind/stale pose):** if the drone gets no position for more than 2 s, it makes a controlled landing. A short dropout (0.6 s) is flown through.
- **Tilt limit:** if the drone tilts too far, the motors cut.
- **Battery:** the drone lands when the battery is low.
- **Stream timeout:** if laptop setpoints stop for 0.3 s, the drone holds its position.

## On the laptop (`swarm/sep_guard.py`, `swarm/conflict_guard.py`)
- **Communication loss:** if a drone sends no status for 1 s, only that drone lands and the rest carry on.
- **Inter-drone distance failsafe (conflict guard, GUI toggle):** each drone has its own clock, and the clocks are kept in sync.
  - It uses a look-ahead to predict conflicts. When a conflict is close, the drones slow down, back up or step aside, and the rest of the swarm holds until the conflict clears.
  - All distances are derived from the configuration.
  - A drone that cannot follow its path lands only after its neighbours have moved clear.
- **Operator controls:** Ctrl-C once makes all drones land; twice cuts the motors. The GUI has Land and Cutoff buttons.

## Gazebo results

| Fault | Failsafe | Closest approach | Outcome |
|---|---|---|---|
| drone2 stalls 8 s on the circle | conflict guard (clock sync) | 0.357 m | The swarm waited for drone2; all 4 finished |
| drone2 pushed 0.35 m into drone3 | conflict guard | 0.168 m | Neighbours moved clear, then drone2 landed; 3 finished |
| drone3 link cut + 3 s camera blackout on drone4 | communication loss + camera loss | 0.417 m | Only drone3 landed; drone4 flew through the blackout; 3 finished |
| Same push, guard OFF (reference) | none | **0.045 m** | Near-collision: this is what the guard prevents |

![stall](fin_circle_stall_on.png)
![push](r3_line_push_on.png)
![comm loss + blackout](r3_circle_comm_cam_on.png)
![guard off](v_sepguard_off.png)

Offline fault matrix (42 cases: stalls, pushes, fast and sluggish drones): with the guard ON, the floor held in all 42 (worst 0.154 m). With the guard OFF, it held in 35 of 42.
