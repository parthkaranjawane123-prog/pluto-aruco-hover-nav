# swarm/ - coordination, formations, synchronized trajectories

| File | What |
|---|---|
| `elq_mission.py` | Formation and trajectory maths for **N drones** (no fixed count): `line()` (Task 1: travelling wave, phase shift per drone), `circle()` (Task 2: circle + synchronized z oscillation, `wave_k` waves fixed in space), `hover()`. `evaluate()` = setpoint at time tau, identical to the onboard `mis_eval()` in `control/firmware/src/elq.c` (checked to 3e-7 m). `min_separation()`, `assign_slots()` = nearest-slot assignment with collision-free moves. |
| `elq_swarm.py` | Mission runner: plans the formation for the drones given, runs the pre-flight checks (`safety/`), assigns slots, uploads each drone's mission, arms, takes off, waits until all hold, sends **one shared start time T0** to every drone (synchronization), lands (together or one by one). |

The drone count comes from the command line, never from the code: `elq_swarm.py drone1,drone2,...,droneN`.

```bash
python3 swarm/elq_swarm.py drone1,drone2,drone3,drone4 --formation line   --spacing 0.6 --amp 0.12 --dry-run
python3 swarm/elq_swarm.py drone1,drone2,drone3,drone4 --formation circle --radius 0.5 --waves-per-lap 5 --fixed-slots --dry-run
```
`--dry-run` plans and validates without flying; it needs the links running (`scripts/2_links_start.sh`) for the
drones' positions. On hardware: `scripts/8_line_wave.sh` (Task 1), `scripts/10_circle4_wave.sh` (Task 2).

Circular-wave defaults now derive altitude phase from orbital travel time, so every drone follows
the same 3D trajectory at a time offset. This applies to the CLI/Live runner, firmware-in-loop
simulator, GCS Gazebo, and the built-in preview. Orbit speed and amplitude are constant during
the circular segment; takeoff, slot transit, and landing remain separate. Explicit nonzero
`--ramp-v` / `--ramp-w` retain legacy transient behavior. Use `--waves-per-lap K` for a closed
curve with an integer number of crests; otherwise the entered frequency and speed are preserved.
Existing onboard firmware evaluates the uploaded parameters without a firmware change.
