# Firmware for the drone (Wi-Fi + lasers)

The flight controller (Pluto, **Primus X2**) runs **ws28py**, a fork of Drona Aviation's MagisV2 firmware. On top of
it runs one user program, `PlutoPilot.cpp`, which starts the two lasers and sends their readings to the laptop.

| File | What it is |
|---|---|
| `PlutoPilot.cpp` | the user program (source): receiver = Wi-Fi (`Rx_ESP`), both VL53L1X lasers, the laser lines for the laptop |
| `ws28py_PRIMUS_X2_v1_lasers.hex` | the complete firmware built from ws28py + this `PlutoPilot.cpp` for **PRIMUS_X2_v1** (2026-11-14) — flash it as it is |

## What `PlutoPilot.cpp` does

| Part | Detail |
|---|---|
| Receiver | `Receiver_Mode ( Rx_ESP )`: the drone's own Wi-Fi; the laptop connects to `192.168.4.1:23` |
| Down laser | VL53L1X, no XSHUT wire, `X1Ranging.initAlt ( )`: the flight controller's altitude hold uses it below 190 cm (back on it below 170 cm) and the barometer above |
| Front laser | VL53L1X, XSHUT on **GPIO_6**, `X1Ranging.init ( FRONT, 20, GPIO_6 )`: range only, for the walls. Needs the ws28py build with the side-XSHUT override (2026-11-14): this drone's front laser is not on the default GPIO_16 |
| Laser lines | every 50 ms: `TOF <mm>` (down, raw slant range; nothing when there is no valid reading) and `TFMM <mm>` (front; `TFMM 0` = nothing in range) |
| Laser health | once a second: `LASERS DOWN=<state> FRONT=<state> ALTINIT=<YES/NO> FRONTPIN=<YES/NO>` with `OK`, `NORANGE`, `OFF`, `BOOTFAIL`, `BUSERR` — shown on the website's **Sensors** tab |

`plutoLoop ( )` only runs in Developer Mode, which the laptop keeps on (AUX2 at 1500). Do not use the RGB_3 LED slot
on this drone: GPIO_6 is the front laser's XSHUT.

## Wi-Fi or ELRS

The program contains both receiver lines; one is commented out. **This repository uses `Rx_ESP` (Wi-Fi).** With
`Rx_ELRS` the drone listens to an ExpressLRS receiver on USART1 instead, and its Wi-Fi is **off** — this laptop
program can then no longer reach it. The ELRS version of the whole project, with the firmware telemetry it needs, is
the separate repository **Robotex-Drone-Race-ELRS**. To switch, swap the `//` between the two
`Receiver_Mode` lines (the comment above them explains it), rebuild and flash.

## Flashing

- **Pluto IDE**: open the ws28py project, flash `ws28py_PRIMUS_X2_v1_lasers.hex`.
- **dfu-util** (any OS): hold the drone's BOOT button while plugging in its USB (device `0483:df11`), convert the
  hex once and write it:

  ```
  arm-none-eabi-objcopy -I ihex -O binary ws28py_PRIMUS_X2_v1_lasers.hex ws28py_PRIMUS_X2_v1_lasers.bin
  dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D ws28py_PRIMUS_X2_v1_lasers.bin
  ```

  It erases only the pages it writes: the saved settings and calibrations stay.

After flashing, the website's **Sensors** tab must show `ALTINIT=YES FRONTPIN=YES` and the down laser following
the height when you lift the drone by hand.

## Building from source

`ws28py_source/` is the complete ws28py firmware source (MagisV2 3.9.1 fork) that built the `.hex`, with this
folder's `PlutoPilot.cpp` already in place (the two files are the same; edit both, or copy one over the other).

1. Open `ws28py_source/` as a project in Pluto IDE (or a terminal with the `arm-none-eabi` toolchain).
2. Check that exactly one `Receiver_Mode` line is active in `PlutoPilot.cpp` (`Rx_ESP` for this repository).
3. Build for `PRIMUS_X2_v1`: Pluto IDE, or `make TARGET=PRIMUS_X2_v1`. The result is in `ws28py_source/Build/`
   (not committed).

Its own documentation is in `ws28py_source/README.md` and `ws28py_source/docs/` (APIs in `docs/API/`, the firmware's
architecture in `docs/fw-development-reference/`). Left out of this copy: build output (`Build/`, the prebuilt
`libs/`), the code-index folder and the in-progress development notes; a few firmware docs still link to those
notes.

## Height-hold tuning ideas (not done yet)

Measured on 2026-11-17 at 90 cm: the down laser dropped out ~17 times a minute (fewer readings the more the drone
tilts), and even with the laser the height drifted ±7 cm over several seconds. Two firmware changes could help;
both are **untested**:

- **More laser readings on a dark floor**: lower the VL53L1X minimum return signal (1.5 MCPS in the ST preset) after
  the distance mode is set, in ws28py's `drivers/tof_manager_l1x.cpp`.
- **A firmer height loop**: raise the altitude position gain (`P8[PIDALT]`, 128 = 1 cm/s per cm) to ~160-190 from
  `plutoInit ( )` with `set_PIDProfile ( PID_ALT, … )`, keeping I = 0 and D = 30. Done this way it changes nothing
  in the saved settings. Watch for a slow bobbing; go back if it appears.

## Licence note

The `.hex` is built from MagisV2 / ws28py, whose source files are GPL-3.0-or-later (Drona Aviation).
