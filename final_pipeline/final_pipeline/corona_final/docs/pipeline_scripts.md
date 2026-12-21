# 4-drone hover: Shape Cam (phone + shape markers) + onboard LQR

Saved 26 Nov 2026. Every drone takes off, hovers over its own spot and lands. Positions come from the team's
Shape Cam app on the phone; control runs onboard each drone (elq_final2 firmware, params_d3_final.yaml).

```
phone (Shape Cam app, detects the shape markers)
  -> UDP 8766 on the phone's USB-tethering address
  -> tools/relay.py            -> 127.0.0.1:8766
  -> tools/shapecam_ros_bridge.py   (the team's bridge: dm, image axes, capture stamp from the phone)
  -> /droneN/whycon/raw + /droneN/tag/yaw_raw
  -> onboard_ekf_lqr/host/elq_link.py (one per drone, --raw)  -> drone (onboard LQR)
  -> onboard_ekf_lqr/host/elq_swarm.py droneN --formation hover   (one runner per drone)
```

## Drones and markers (checked 26 Nov, one drone switched on at a time)

| Drone | Wi-Fi | Marker | Shape Cam ID |
|---|---|---|---|
| drone1 | 192.168.0.60 | pentagon | 3 |
| drone2 | 192.168.0.147 | circle with inner dot | 5 |
| drone3 | 192.168.0.35 | plus | 4 |
| drone4 | 192.168.0.105 | triangle with inner dot | 6 |

If a marker moves to another drone, change `MAP` in `env.sh`. A wrong map sends drones each other's positions.

## Run it

Before: Shape Cam app open on the phone (USB tethering on), drones on the floor inside the phone's view,
at least ~0.45 m apart, charged packs (>= 4.0 V at rest; below ~3.8 V they cannot hold 1 m).

| Step | Command | What it does |
|---|---|---|
| 0 | `bash 0_relay_start.sh` | phone -> PC relay (skips if one is already running) |
| 1 | `bash 1_bridge_start.sh` | Shape Cam -> ROS topics. `bash 1_bridge_start.sh --yaw-const 0` = constant heading instead of the camera's |
| 2 | `bash 2_links_start.sh` | (re)starts the 4 drone links, uploads parameters. **Run again after every power-cycle / battery swap** |
| 3 | `bash 3_check.sh` | every drone must say READY (parameters checked, clock < 150 ms, pose < 0.3 s old) |
| 4 | `bash 4_hover.sh 1.0 15` | take off, hover at 1.0 m over each drone's own spot for 15 s, land. **27 Nov: one runner for all drones** (`elq_swarm.py --own-spots`): one shared start time and one landing, even if a drone lifts off late. Optional 3rd argument: drones, e.g. `"1 3"` |
| 8 | `bash 8_line_wave.sh [height spacing amp freq duration psi cx cy lat_amp]` | line wave, trajectory onboard: slots on one line (nearest slot per drone), height wave 0.12 m @ 0.14 Hz for 40 s by default, one shared start time. `DRY=1 bash 8_line_wave.sh` = plan only |
| **5** | **`bash 5_land.sh`** | **land everyone now (controlled), then disarm on the ground** |
| 6 | `bash 6_disarm_NOW.sh` | EMERGENCY only: motors off at once, drones in the air fall |
| 7 | `bash 7_stop_all.sh` | end of session: land, then stop links and bridge |

Run the scripts from this folder:
`cd <arena workspace>/flights/shapecam_4drone_hover_26nov`.

Watch a flight: `tail -f run_logs/hover_*.txt` (line wave: `run_logs/linewave_*.txt`). Flight data (each drone's elq/fc csv): `flight_logs/`.

## What can stop a drone (all seen on 26 Nov)

| Message / symptom | Cause | Fix |
|---|---|---|
| `link round trip too slow` | drone power-cycled after its link started | `bash 2_links_start.sh` |
| `take-off spot outside the camera view` | spot beyond `--cam-x-lim 1.5` / `--cam-y-lim 1.0` in 4_hover.sh | move the drone inwards |
| `TIMEOUT waiting for clock sync + fresh poses` / NOT READY with old pose | Shape Cam does not see that marker | flatten / uncover / reprint the marker |
| lands by itself, fault 4 (blind) | marker lost in the air for > 0.5 s | same |
| lands by itself, fault 16, or throttle stuck at 1900 | pack too weak to lift | charge / swap the pack, then step 2 |
| `crash` in 3_check.sh | the drone fell or was disarmed in the air | inspect it, power-cycle, step 2 |

## Results 26 Nov (1.0 m, packs 3.6-3.9 V)

- 18:53 (camera heading): drone3 73 s at 2.6 cm x/y, drone4 71 s at 2.9 cm; drone1 too weak to lift; drone2 lost its marker after 27 s.
- 19:19: drone1, drone2, drone3 hovering together at ~1.0 m; drone4's marker dropped out just before take-off.
- 24 Nov 15:11 / 15:30 (same pipeline, fresher packs): all four flew; 15:30 line + wave: x/y 1.9-4.3 cm.

`flight_logs/today_26nov/` has the 26 Nov runs' logs.

## 27 Nov changes

- drone3 is now Pluto_2026_2564 at 192.168.0.69 (marker 7, square with dot), flashed with elq_final2 (its previous
  flash, the team's build, is in `<fw backups>/drone2564/`). The old drone3 (.35) spun and crashed in every flight
  (yaw torque it cannot hold, props on only): set aside; its config is `onboard_ekf_lqr/config_drone3_35.yaml.bak`.
- 4_hover.sh: one synchronised runner (`--own-spots`). The old one-runner-per-drone script, where each drone had its
  own timeline (drone1 lifting 3 s late landed 3 s late, and drone3 landed in its downwash at 00:21), is
  `4_hover_separate_runners_OLD.sh`. Checked against fake links: `onboard_ekf_lqr/host/test_ownspots_fake.py`.
- 8_line_wave.sh: the 24 Nov 15:30 line wave, ready to fly.
- The phone stays awake on USB (`adb shell svc power stayon usb`); if Shape Cam sends nothing, check the screen first.
