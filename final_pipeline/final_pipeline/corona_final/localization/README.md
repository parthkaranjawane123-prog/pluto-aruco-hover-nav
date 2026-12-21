# localization/ - external vision-based positioning

| Path | What |
|---|---|
| `phone/` | Shape Cam Android app (source + `shapecam.apk`): overhead phone camera, on-phone marker detection, **drone identification by marker shape** (pentagon 3, circle-dot 5, square-dot 7, triangle-dot 6), camera calibration board |
| `relay.py` | forwards the phone's UDP packets (USB tethering, port 8766) to 127.0.0.1 |
| `shapecam_ros_bridge.py` | marker ID -> drone name (`--map`), camera-to-arena mapping, publishes `/droneN/whycon/poses` + `/raw` (PoseArray) and `/droneN/tag/yaw` |
| `start_camera_gcs.sh` | relay + bridge, started by the GUI's Live tab (fleet from `config/gcs/fleet.yaml`) |

**Missing, invalid or outdated measurements:** every pose carries its capture time. `control/elq_link.py` drops old
poses, the onboard filter fuses each pose at its capture time (delay compensation) and raises `ELQ_FAULT_STALE` /
`ELQ_FAULT_BLIND` when poses stop (`safety/`). The GUI marks a drone whose camera track is lost.

Marker map: `MAP` in `scripts/env.sh` and `tag_id` in `config/gcs/fleet.yaml`.


## Shape Cam

`phone/shape_app` is the app: shape markers or its own AprilTag pipeline ( Markers switch ), the front-vote heading
for the shape markers, and a live preview stream over Wi-Fi ( Stream ). Same UDP packets on 8766, so `relay.py` -> `shapecam_ros_bridge.py` ->
`/droneN/whycon/poses`, `/droneN/tag/yaw_raw` are unchanged. The GCS starts it ( Live tab camera ) with
`start_camera_gcs.sh`, which now runs from the repository or Docker and uses the app's heading ( `YAW_CONST=0` forces the
old constant heading ). Build / install the app: `phone/shape_app/install.sh` ( `phone/shapecam.apk` is the prebuilt app ).
