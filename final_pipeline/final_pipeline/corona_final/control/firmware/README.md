# Firmware: elq_final2 (the firmware on all four drones, 27 Nov 2026)

**File: [`hex/elq_final2_PRIMUS_V5.bin`](hex/elq_final2_PRIMUS_V5.bin)**, in this repo on branch
`final-circle-wave`, folder `control/firmware/hex/` (the same image is also on branch `final-line-wave`).

| | |
|---|---|
| Name | `elq_final2_PRIMUS_V5.bin` |
| sha256 | `802cf456868ed4cf8fe38e8a6391182fa3c7313a010c06e7323da0a34960e01f` ([`hex/SHA256SUMS`](hex/SHA256SUMS)) |
| Size | 146 692 bytes (raw image from address 0x08000000) |
| Board / chip | Pluto 1.2, PRIMUS_V5 target, STM32F303 flight controller |
| Built | 23 Nov 2026 11:13, on the arena PC, by `build.sh` + `patch_fw.py` |
| Base | stock Drona MagisV2 v3.9.1 (the 2026 baseline, [`baseline/PRIMUS_V5_3.9.1_release.bin`](baseline/), upstream commit in [`baseline/build_inputs.txt`](baseline/build_inputs.txt)) |
| Parameter layout | 15; loads `../config/params_d3_final.yaml` with checksum ab8912dd (drone1 since 27 Nov 03:2x: `params_d3_final_drone1.yaml`, ramp start 1600, checksum 56b9a751) |
| Original on the arena PC | `<arena workspace>/onboard_ekf_lqr/firmware/hex/elq_final2_PRIMUS_V5.bin` |

## What it is

Stock MagisV2 v3.9.1 plus our onboard control module **elq** (estimator + LQR), hooked into the stock main loop.
At 100 Hz on the flight controller it runs:
- **Sensor fusion:** three linear Kalman filters (x, y, height). They combine the camera pose (sent over Wi-Fi with its
  capture time), the IMU and the barometer. A late pose is fused at its capture time from a 0.40 s history, then the
  filter re-runs to now.
- **LQR** on x, y and height. It writes roll, pitch and throttle sticks into the stock angle loop and mixer. Yaw is the
  stock firmware's own rate loop, plus a camera heading hold (off in effect with the constant camera yaw).
- **Onboard trajectory:** hover, line or circle, with the height wave and a min-jerk move to the slot, all from one
  shared start time T0 converted with the drone's clock offset.
- **Sequence and failsafes:** take-off ramp and lift-off detection, climb, hold, landing, up to 2 s of blind flight,
  fence, ceiling, tilt cut-off, battery. The stock RC-loss and battery landings are replaced while elq flies.

Name: the 23 Nov tuning builds were `elq_final`, **`elq_final2`** and `elq_final3`. `elq_final2` = `elq_final` plus one
mixer fix: when yaw gives way to lift (lift-first mixer), its share drops at once and comes back over `mix_yaw_rel_s`
(0.5 s), instead of pulsing with roll and pitch.

## Which drone has it

| Drone | Address | How we know |
|---|---|---|
| drone1 | 192.168.0.60 | last flash: elq_final2 (23 Nov 11:14); nothing written since. Read-back failed twice on 26 Nov |
| drone2 | 192.168.0.147 | read back from the drone 26 Nov 21:44: program identical byte for byte |
| drone3 (Pluto_2026_2564) | 192.168.0.69 | flashed and verified 27 Nov 01:05 |
| drone4 | 192.168.0.105 | last flash: elq_final2 (24 Nov 12:21); nothing written since. Read-back failed twice on 26 Nov |

## Flash it

Drone on the floor, disarmed, on the router, no link connected to it:
```bash
python3 ../tools/stm32_wifi_flash.py --ip <drone ip> --backup-dir <folder> write hex/elq_final2_PRIMUS_V5.bin
```
The flasher backs up the whole 256 KB first, erases only the program pages, keeps the settings page (calibration),
verifies, and restarts the flight controller. **Then unplug the battery once:** after a Wi-Fi flash the IMU stays silent
until a power cut. Check with the link: parameters must load with checksum ab8912dd.

## Source

[`src/`](src/) (`elq.c`, `elq.h`, `elq_params.h`, `elq_defaults.h`), [`fc/elq_fc.cpp`](fc/elq_fc.cpp),
[`patch_fw.py`](patch_fw.py), [`build.sh`](build.sh).
This is the source as of 23 Nov 12:48: `elq_final2` plus one appended parameter, `u_slew` (stick rate limit, default 0 =
off, about 8 lines in `elq.c` near line 739). That later state built `elq_final3`. The tree exactly as it was at 11:13
was not saved. The binary above is the one the drones ran.
