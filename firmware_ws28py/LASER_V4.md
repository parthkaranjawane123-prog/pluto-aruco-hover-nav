# Laser v4 (2026-11-22)

Laser v4 is laser v3 with **separate light thresholds for the two lasers**.
- The height laser keeps v3's low threshold (it worked: 84–97 % valid at 140–149 cm).
- The front laser goes back up to 1.0 MCPS. At 0.5 it gave single false readings that stopped the drone at walls it
  should fly through (2026-11-22 14:53: three false stops at 8, 32 and 43 cm).

| Setting | v1 | v2 | v3 | v4 |
|---|---|---|---|---|
| Laser measuring time / reading period | 45 / 50 ms | 120 / 130 ms | 120 / 130 ms | 120 / 130 ms |
| Sink speed to a set_height target | 30 cm/s | 50 cm/s | 50 cm/s | 50 cm/s |
| Light threshold, **height** laser | 1.5 MCPS | 1.5 | 0.5 | **0.5** |
| Light threshold, **front** laser | 1.5 MCPS | 1.5 | 0.5 | **1.0** |

Files:
- `ws28py_source/src/main/target/PRIMUS_X2_v1/target.h`: `L1X_SIGNAL_LIMIT_DOWN_MCPS 0.5f` and
  `L1X_SIGNAL_LIMIT_SIDE_MCPS 1.0f`
- `ws28py_source/src/main/drivers/tof_manager_l1x.cpp`: picks the limit per laser (`id == TOF_DOWN`)

## Build and flash

1. In Pluto IDE open `ws28py_source/` and do a full build for **PRIMUS_X2_v1**.
2. The `.hex` in `Build/PRIMUS_X2_v1/` must have today's date. Flash it.
3. Website **Sensors** tab: check `ALTINIT=YES FRONTPIN=YES`.
4. Hand test:
   - Hold it at ~145 cm over the mat: `DOWN=OK` most of the time, as with v3.
   - Point the front at a wall from ~40 cm: `FRONT=OK`.

## What to check in the next log (Claude can measure it)

- **Front laser:** fewer single false readings than v3 (v3: 12 blips in one flight).
- **Front laser:** the black wall is still seen early enough to stop at ~40 cm.
- **Height laser:** unchanged from v3.

If the black wall is now seen too late, try `L1X_SIGNAL_LIMIT_SIDE_MCPS 0.75f`.

## Back to v3, v2 or v1

- v3: flash `../backups/laser_v3/ws28py_PRIMUS_X2_v1_laser_v3.hex`
- v2: flash `../backups/laser_v2/ws28py_PRIMUS_X2_v1_laser_v2.hex`
- v1: flash `../backups/working_laser_v1/ws28py_PRIMUS_X2_v1_lasers.hex`
