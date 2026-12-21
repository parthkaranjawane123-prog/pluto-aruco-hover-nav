# config/ - everything that changes between setups (nothing hard-coded)

| Path | What |
|---|---|
| `drones/config_droneN.yaml` | drone name, IP, port, onboard id; one file per drone (add `config_drone5.yaml` ... for more drones) |
| `params/params_d3_final.yaml` | onboard controller parameters: filter, LQR scales, take-off, yaw hold, fence / ceiling / failsafe limits. `params_d3_final_drone1.yaml` = a per-drone override. |
| `gcs/fleet.yaml` | GUI fleet: drone ids, IPs, marker ids, colours, topics, firmware path |
| `gcs/camera.yaml`, `gcs/camera_live.yaml` | arena size, camera-to-arena transform (simulation / live) |
| `gcs/thresholds.yaml` | battery, link, camera and collision (separation warn / critical) limits |
| `gcs/mission.yaml` | default formation parameters (line / circle, spacing, radius, height, amplitude, period, speed) |
| `env/` | exact software versions of the arena PC (ROS, Python packages) |

Shape Cam marker -> drone map for the scripts: `MAP` in `scripts/env.sh`.
