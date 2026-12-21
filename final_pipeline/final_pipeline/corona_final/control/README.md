# control/ - position and altitude control, closed-loop drift correction

Control runs **onboard** the flight controller (stock Drona MagisV2 v3.9.1 + our `elq` module) at 100 Hz.

| Path | What |
|---|---|
| `firmware/src/elq.c, elq.h` | 3 delay-compensated Kalman filters (x, y, z: camera + IMU + barometer, 0.40 s pose history) = closed-loop drift correction; LQR on x / y / z; onboard trajectory `mis_eval()`; take-off / landing state machine; failsafes (`safety/`) |
| `firmware/src/elq_params.h, elq_defaults.h` | parameter table (filters, gains, limits) and the generated LQR gains |
| `firmware/fc/elq_fc.cpp`, `patch_fw.py`, `build.sh` | glue into MagisV2 (sensors in, sticks into the stock angle loop and mixer; MSP 226/227/229) and the build on stock 3.9.1 |
| `firmware/hex/elq_final2_PRIMUS_V5.bin` | the image flown on 27 Nov (sha256 in `firmware/hex/SHA256SUMS`); `firmware/baseline/` = stock 3.9.1 |
| `elq_design.py` | LQR design (x/y and z gains) -> `firmware/src/elq_defaults.h` |
| `elq_link.py` | one per drone: MSP over TCP to the drone's Wi-Fi, timestamped camera poses at 20 Hz, status at 5 Hz, two-way clock sync, parameter upload + read-back (checksum) |
| `elq_msp.py`, `elq_probe.py` | MSP protocol; props-off bench probe |
| `tools/` | Wi-Fi flashing (`stm32_wifi_flash.py`), accelerometer calibration, Wi-Fi setup, drone discovery |

Gains and limits: `config/params/params_d3_final.yaml` (uploaded by every link; checksum ab8912dd on 27 Nov).
