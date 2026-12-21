# sim/ - simulation environment and tests (Task 1 and Task 2)

| Path | What |
|---|---|
| `sim2real/` | **The Gazebo simulation**: the 4 drones with the real swarm's configuration. Stock MagisV2 3.9.1 firmware SITL, the onboard controller `elq.c` ported to `ros/pluto_control/elq_sim.py`, the repository's own runner `swarm/elq_swarm.py` and `config/params`, phone-camera geometry and latency. Line + Z wave, circle + Z wave, camera / link loss, inter-drone distance failsafe (`--drift`), replicas of the 27 Nov hardware runs, rubric metrics vs the real logs. See `sim2real/README.md`. |
| `ros/` | ROS 2 Humble + Gazebo Fortress SITL: `magis_sitl` (MagisV2 firmware compiled for the PC: `magis_sitl_node` = the 3.2.2-based tree, `magis_sitl_node_391` = stock 3.9.1, `firmware:=391`), `pluto_description` (model, world), `drona` (messages, AprilTag poses), `pluto_control` + `pluto_swarm` (laptop controllers, launch files for 1-10 drones: the GCS Gazebo mode; `elq_sim.py` for sim2real). Built by `./build.sh`. |
| `elq/` | Failsafe / robustness simulation: `swarm_sim.py`, N drones running the **real onboard C code** (`control/firmware/src/elq.c`, compiled by `build_lib.sh`) with plant, sensor, camera and Wi-Fi models |
| `tests/` | `test_elq.py` (C vs Python parity, delayed fusion, parameters, protocol), `test_ownspots_fake.py` (runner against fake links), `test_sep_guard.py` (distance failsafe) |

```bash
./build.sh                                             # once ( both firmware builds )
# Gazebo from the GCS ( Simulation -> Gazebo -> Start configuration ), or by hand:
source env.sh; ros2 launch pluto_swarm line.launch.py   # Task 1
source env.sh; ros2 launch pluto_swarm circle.launch.py # Task 2
# Gazebo, 4 drones, the real configuration
sim/sim2real/run_all.sh                                # Task 1 line + wave, Task 2 circle + wave, camera / link loss
sim/sim2real/run_final_replicas.sh                     # the 27 Nov hardware runs, final parameters
sim/sim2real/run_mission.sh sep_on --drift drone2=12:6:0,-0.35 -- drone1,drone4,drone2,drone3 --formation line \
    --psi 90 --spacing 0.4 --min-sep 0.4 --height 1.0 --duration 40 --stagger --force   # distance failsafe
PYTHONNOUSERSITE=1 python3 sim/sim2real/summarize.py    # metrics + sim-vs-real plots -> logs/sim2real/results
# onboard C code in the loop, N drones, Wi-Fi / camera / wind models
python3 sim/elq/swarm_sim.py --formation line   --n 4
python3 sim/elq/swarm_sim.py --formation circle --n 4
# tests
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest sim/tests -q
```

Logs and results of simulation runs: `logs/sim2real/` (simulation, never mixed with the physical-flight folders).
