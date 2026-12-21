# Rerun the circle wave on another PC

Everything below comes from this folder. Nothing is fetched from the arena PC.

## 0. What you need

| Item | Used on 27 Nov |
|---|---|
| 4 Pluto 1.2 drones (PRIMUS_V5 board) | drone1 Pluto_2026_2511, drone2, drone3 Pluto_2026_2564, drone4 Pluto_2026_2497 |
| A 2.4 GHz Wi-Fi router the drones join (station mode) | the lab router, 192.168.0.x, PC wired to it |
| A PC | Ubuntu 22.04, ROS 2 Humble, python3 3.10 with numpy, PyYAML, scipy, pytest; gcc for the tests |
| An Android phone + USB cable, mounted overhead looking down | moto g57 power, about 2.68 m above the floor |
| Printed markers | `phone/shape_markers/markers_print_A4.pdf` at 100 %, matte paper. On 27 Nov: drone1 pentagon (3), drone2 circle + dot (5), drone3 square + dot (7), drone4 triangle + dot (6) |
| Charged packs | at least 4.0 V at rest (4.12-4.19 V on 27 Nov) |

## 1. Get the folder

```bash
cd corona_final   # the repository root
```

## 2. Check the PC

```bash
bash setup.sh             # lists what is missing; bash setup.sh --install adds the Python packages with pip --user
bash sim/build_lib.sh && python3 -m pytest test -q      # onboard code tests: 10 passed
```

## 3. Phone

1. Install the app: `adb install -r phone/shapecam.apk` (Shape Cam; it sends the same packets as on the 27 Nov flights), or build it from
   `phone/shape_app/` (see its README: release build, JDK 17, Android SDK 35).
2. Mount the phone overhead, looking straight down, with all four drone spots in view.
3. In the app: set the camera height (2.68 m on 27 Nov), and do the floor and level setup the app asks for.
4. Plug the phone in and turn on USB tethering. Check: `ip -4 -br addr | grep enx` shows the PC's tethering address.
5. In the app, set the target to that PC address, port **8766**, and start streaming.
6. Keep the screen on while it's plugged in: `adb shell svc power stayon usb`. With the screen off, the camera stops and
   nothing is sent. On 27 Nov this cost 13 minutes.

## 4. Drones

1. **Router:** each drone in station mode on your router. Join the drone's own network (`Pluto_XXXX`) from a laptop, then
   `python3 tools/wifi_setup.py station <router SSID> <router password>`, then `python3 tools/wifi_setup.py mode 1`,
   then power-cycle the drone.
2. **Addresses:** `python3 tools/find_drones.py --net 192.168.0` (Plutos do not answer ping; this tries TCP 23). Put each
   address into `config/config_droneN.yaml` (`drone: ip:`). Reserve the addresses on the router.
3. **Firmware:** flash `elq_final2` on every drone, drone on the floor with no link connected:
   `python3 tools/stm32_wifi_flash.py --ip <ip> --backup-dir backups write firmware/hex/elq_final2_PRIMUS_V5.bin`,
   then unplug the battery once. Details: [`firmware/README.md`](firmware/README.md).
4. **Calibrate the accelerometer:** the drone flat on a level floor, with no link connected:
   `python3 tools/acc_calibrate.py --ip <ip>` (or use the Pluto app). Calibrate the compass by hand with the Pluto app.
5. **Props:** tight on their shafts, each matching its motor's direction. On 27 Nov a loose prop delayed drone3's
   take-off by 3 s.
6. **Markers:** one per drone, flat, front dot up. If you use other IDs, change `MAP` in `pipeline/env.sh`
   (`<marker id>:droneN`).
7. **Spots:** one drone: anywhere near the circle. Four drones: a diamond 50 cm from the centre mark (one drone per slot,
   0/90/180/270 deg); check with `bash pipeline/12_place.sh` until it says OK.
8. **drone1 (the one needing the most throttle):** its parameter file `config/params_d3_final_drone1.yaml` starts its
   take-off ramp at 1600. For another drone, make `config/params_d3_final_droneN.yaml` the same way; `2_links_start.sh`
   picks it up.

## 5. Fly

```bash
cd pipeline
bash 0_relay_start.sh            # phone tethering address -> 127.0.0.1:8766
bash 1_bridge_start.sh           # Shape Cam -> ROS topics (YAW=cam bash 1_bridge_start.sh = real camera heading, see REPORT)
bash 2_links_start.sh            # one elq_link per drone; run again after any power cycle
bash 3_check.sh                  # every drone READY (says NO STATUS if a drone is off)
bash 9_circle_wave.sh 2          # ONE drone (here drone2): circle r 0.4 m, 1.0 m, +-12 cm, 1 lap; DRY=1 = plan only
bash 11_views.sh preview         # four drones: the planned shared path with moving setpoints in RViz (sends nothing)
bash 12_place.sh                 # placement until OK
bash 11_views.sh live            # live RViz per drone + all four (before the flight: records missions and floor)
bash 10_circle4_wave.sh          # FOUR drones: r 0.5 m, 0.8 m, +-8 cm, 5 waves per lap, landing one at a time
bash 5_land.sh                   # land all, any time (6_disarm_NOW.sh = emergency motors off)
bash 7_stop_all.sh               # end of session (stop it: the camera log grows ~4 MB a minute)
```
Logs: `pipeline/run_logs/` (runner, links, bridge, camera stream, views) and `pipeline/flight_logs/` (per-drone CSVs).

## 6. Analyse

```bash
python3 host/analyze_circle.py drone2 --t0 <T0> --mission pipeline/run_logs/<views folder>/mission_drone2.json \
  --flight pipeline/flight_logs --camera pipeline/run_logs/shapecam_<time>.jsonl --tag 5 --out <folder>
```
T0 is in the link log (`command start <T0>`); the mission file is written by the live view (`11_views.sh live`, or
`run_logs/circle_dN_*/` for single-drone runs). Tags: drone1 3, drone2 5, drone3 7, drone4 6. For the 27 Nov flights:
`bash analysis/run_all.sh`.

## Known limits

- **Firmware source:** `firmware/src` is the `elq_final2` source plus one parameter that's off (see `firmware/README.md`).
  The flown binary is included.
- **Firmware build:** building `elq_final2` from source needs the upstream MagisV2 tree (commit in
  `firmware/baseline/build_inputs.txt`) and an ARM toolchain. Neither was set up on the arena PC on 27 Nov; flash the
  included binary instead.
- **Untested here:** `tools/acc_calibrate.py` and `tools/find_drones.py` were written on 27 Nov for this folder and not
  run against a drone before being committed. They use the same MSP command and TCP check that were used by hand that
  night.
