# Laser v2 (2026-11-21)

Working laser v1 plus three changed values. The goal is more valid height-laser readings over the dark mat at
140 cm (v1 got only 5–23 %), so the height stays steadier, and a faster wall drop.

| Setting | File | v1 | v2 |
|---|---|---|---|
| Laser measuring time per reading `L1X_TIMING_BUDGET_US` | `ws28py_source/src/main/target/PRIMUS_X2_v1/target.h` | 45000 µs | **120000 µs** |
| Time between readings `L1X_SAMPLE_PERIOD_MS` (down and front laser) | same | 50 ms (20/s) | **130 ms (~7.7/s)** |
| Sink speed to a set_height target `ALT_CMD_MAX_DESCENT_CMS` | `ws28py_source/src/main/flight/altitudehold.cpp` | 30 cm/s | **50 cm/s** |

Everything else is the same as v1: Medium mode, set_height (MSP 227), climb speed, landing and `PlutoPilot.cpp`.
The flight controller's laser handling (dropout time, sample counts) follows the new period by itself. The laser
lines to the laptop still come every 50 ms; between readings they repeat the last value.

## Build and flash

1. In Pluto IDE open `ws28py_source/` and build for **PRIMUS_X2_v1** (or `make TARGET=PRIMUS_X2_v1`).
2. Flash the new `.hex` from `ws28py_source/Build/`. Save a copy as `ws28py_PRIMUS_X2_v1_laser_v2.hex`.
3. Website **Sensors** tab: check `ALTINIT=YES FRONTPIN=YES`, then lift the drone by hand. The down laser must
   follow the height.

## Test flight (1–2 min at 140 cm, line following)

Compare with laser v1:

| | v1 at 137–140 cm | v2 |
|---|---|---|
| Height laser valid | 5–23 % | ? |
| Height up/down (typical) | ±12–18 cm | ? |
| Front laser first sees the black wall at | 6–42 cm | ? |

Ask Claude to review the log. It measures these numbers.

Watch for:
- slow height bobbing
- the down laser showing `NORANGE` more often than before
- a hard bounce at the bottom of the wall drop

If any of these happens, go back to v1.

## Back to v1

- Quickest: flash `../backups/working_laser_v1/ws28py_PRIMUS_X2_v1_lasers.hex` (the v1 firmware), or
  `ws28py_PRIMUS_X2_v1_lasers.hex` in this folder, which is the same file.
- Source: copy `target.h` and `altitudehold.cpp` from `../backups/working_laser_v1_source/` back to their folders.
