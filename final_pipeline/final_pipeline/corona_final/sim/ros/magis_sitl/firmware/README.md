# Bundled MagisV2 firmware (unmodified)

`MagisV2/` holds the parts of the MagisV2 (Pluto) flight-controller firmware that
`magis_sitl` compiles for the PC:

- `MagisV2/src/main/`, `MagisV2/lib/main/`, `MagisV2/PlutoPilot.cpp`, `MagisV2/PlutoPilot.h`

They are a verbatim copy of the firmware checkout (copied 2026-11-15). Do not edit them:
the simulator must run exactly the code that runs on the drone. Hardware-only code is
replaced by `../sitl/` at build time, not by changing these files.

To build against another firmware checkout instead:

```bash
colcon build --symlink-install --cmake-args -DMAGIS_DIR=/path/to/MagisV2
```

MagisV2 is licensed under the GNU GPL v3; see `MagisV2/LICENSE`.
