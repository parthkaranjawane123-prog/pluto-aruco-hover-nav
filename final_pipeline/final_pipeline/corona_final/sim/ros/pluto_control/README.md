# pluto_control - position controller for one Pluto

Camera pose (AprilTag, `/apriltag/poses`) -> RC commands over MSP (TCP: simulator 127.0.0.1:2323+,
real drone its IP, port 23). Height = camera depth fused with the accelerometer. While FLYING with a
fresh camera pose the firmware baro alt-hold is OFF (AUX3 = 1000) and the height PID drives the
throttle around MANUAL_HOVER_THROTTLE. Take-off, landing, camera-stale hold and pose loss switch
alt-hold back on.

In a swarm mission `pluto_swarm`'s line/circle.launch.py starts one controller per drone; the commands
below are for flying / tuning ONE drone by hand.

## Files
| file | what it is |
|---|---|
| control_sim.py | the flight controller |
| state_estimator.py | position / velocity estimator (camera + accelerometer) |
| pid_controller.py | PID |
| auto_tuning.py | automatic gain identification; writes gain_limits.json and **tuned_gains.yaml** here |
| tuned_gains.yaml | the gains found by auto_tuning.py; **control_sim.py loads it at start** |
| check_error.py | measures hold error (only listens; safe on the real drone) |

## Run (simulator)
```bash
# every terminal: source /opt/ros/humble/setup.bash && source drona_swarm_ws/install/setup.bash
# T1 sim with one drone + T2 AprilTag poses
PLUTO_DRONES=1 ros2 launch magis_sitl pluto_sitl.launch.py msp_tcp_port:=2323
ros2 launch drona apriltag.launch.py
# T3 controller (loads tuned_gains.yaml if present)
ros2 run pluto_control control_sim.py
# T4 either auto-tune ...
ros2 run pluto_control auto_tuning.py
#    ... or fly with the saved gains and measure the error
ros2 service call /drone/arm std_srvs/srv/Trigger
ros2 topic pub --once /drone/setpoint geometry_msgs/msg/Point "{x: 0.0, y: 0.0, z: 1.0}"
ros2 run pluto_control check_error.py 30
ros2 topic pub --once /drone/setpoint geometry_msgs/msg/Point "{x: 0.0, y: 0.0, z: 0.0}"   # land
```

## Run (real drone)
Same, without T1 (AprilTag from your camera: `ros2 launch drona apriltag.launch.py image:=... camera_info:=... tag_id:=<id>`), and point control_sim.py at the drone:
```bash
ros2 run pluto_control control_sim.py --ros-args -p ip:=192.168.4.1 -p port:=23
```
Use another gains file with `-p gains_file:=/path/to/file.yaml`. Delete or rename
tuned_gains.yaml to fly with the built-in KP_/KI_/KD_ values.

### Before the first real flight with alt-hold off
- Check `MANUAL_HOVER_THROTTLE` in control_sim.py (1500 in the sim, which the user also reports
  for the real Pluto). The z integrator corrects a small error, but a large one makes the
  switch from alt-hold to manual throttle jump.
- Fly first at low height over a soft surface. If height control misbehaves, landing (setpoint
  z = 0) or `/drone/disarm` still work exactly as before; landing switches alt-hold back on.

## Result (simulator, 2026-11-15, 40 s hover at x=0 y=0 h=1.0 m with tuned_gains.yaml)
| axis | mean error | max | within 2 cm | true wobble (std) |
|---|---|---|---|---|
| x | 0.90 cm | 3.4 cm | 92% | 1.29 cm |
| y | 1.17 cm | 2.7 cm | 92% | 1.10 cm |
| height | 0.77 cm | 3.5 cm | 95% | 0.50 cm |
