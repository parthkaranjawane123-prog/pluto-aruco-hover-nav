# Laser v3 (2026-11-22)

Laser v3 is laser v2 plus one change: the lasers accept weaker returns from the dark mat.
- v2 flown at 140 cm (2026-11-22 12:33): the height laser was valid only 12 % of the time.
- The chip threw most results away as "too little light" (`SIGNAL_FAIL`).

| Setting | v1 | v2 | v3 |
|---|---|---|---|
| Laser measuring time / reading period | 45 ms / 50 ms | 120 ms / 130 ms | 120 ms / 130 ms |
| Sink speed to a set_height target | 30 cm/s | 50 cm/s | 50 cm/s |
| **Minimum returned light for a valid reading** | 1.5 MCPS | 1.5 MCPS | **0.5 MCPS** |

Files:
- `ws28py_source/src/main/target/PRIMUS_X2_v1/target.h`: `#define L1X_SIGNAL_LIMIT_MCPS 0.5f`
- `ws28py_source/src/main/drivers/tof_manager_l1x.cpp`: applies the limit after the timing setup. The step code
  `TOF_L1X_STEP_SIGNAL_LIMIT` is added at the end of the list in `tof_manager_l1x.h`.

The limit applies to **both lasers**. The front laser may then also see the black wall from further away.

What still protects against wrong readings:
- the sigma limit (90 mm) stays
- the flight controller still checks a returning laser against its barometer estimate (50 cm)
- the laptop still holds a height jump for 0.6 s before believing it

## Build and flash

1. In Pluto IDE open `ws28py_source/` and do a full build for **PRIMUS_X2_v1**.
2. The new `.hex` in `Build/PRIMUS_X2_v1/` must have today's date. Flash it.
3. Website **Sensors** tab: check `ALTINIT=YES FRONTPIN=YES`. Lift it by hand to ~140 cm over the mat. `DOWN=OK` should
   show most of the time.

## Test (1–2 min line following at 140 cm)

Send Claude the log. It compares:

| | v1 | v2 | v3 |
|---|---|---|---|
| Height laser valid at 137–140 cm | 5–23 % | 12 % | ? |
| Height up/down | ±12–18 cm | ±12 cm | ? |

Watch for:
- **height jumping** while the laser shows OK (weak readings too noisy): try 0.75 or 1.0 instead of 0.5
- **false wall stops** with nothing ahead (the front laser seeing ghosts)

## Back to v2 or v1

- v2: flash `../backups/laser_v2/ws28py_PRIMUS_X2_v1_laser_v2.hex`, or delete the `L1X_SIGNAL_LIMIT_MCPS` line and rebuild.
- v1: flash `../backups/working_laser_v1/ws28py_PRIMUS_X2_v1_lasers.hex`.
