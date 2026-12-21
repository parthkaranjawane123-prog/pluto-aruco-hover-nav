# ROS 2 topic mapping - what the GUI needs and where to change it

The GUI never talks to ROS directly. `backend/app/ros/bridge_node.py` (separate process) subscribes
to your topics and sends small JSON messages to the backend. **Only 3 places can ever need editing.**

## 1. The important topics (edit `config/fleet.yaml` + `config/camera.yaml`)

| What you see on the GUI | Topic (default) | Edit here |
|---|---|---|
| Armed state, battery, target setpoint, tracking error, mode, failsafe flag | `/drone/control_state`, `/Pluto_2/drone/control_state`, `/Pluto_3/...`, `/Pluto_4/...` | `fleet.yaml` → `drones[].control_state_topic` |
| Which message type those topics use + which field is which | `pluto_msgs/msg/ControlState` (**placeholder**) | `fleet.yaml` → `ros.control_state.msg_type` and `ros.control_state.fields` |
| Drone positions on the top-down view, camera in/out detection | `/whycon/poses` (or `/apriltag/poses`) | `camera.yaml` → `localization.topic`, `.msg_type`, and `fleet.yaml` → `drones[].pose_index` / `tag_id` |
| Live camera footage | `/image/tags` | `camera.yaml` → `image.topic`, `.msg_type` (`Image` or `CompressedImage`) |
| Mission name, planned trajectories, 4→3 replanning | `/gcs/mission` (std_msgs/String JSON) | `fleet.yaml` → `ros.mission.topic` |
| Wi-Fi quality | *(no topic)* backend pings each drone IP | `fleet.yaml` → `drones[].ip`, `gcs.ping` |
| Emergency stop | `/gcs/emergency_stop` - **disabled by default** | `fleet.yaml` → `gcs.estop` + `bridge_node.send_estop()` |

### Step-by-step: wiring your real ControlState
```bash
ros2 topic list                                   # confirm the 4 topic names
ros2 topic info /drone/control_state              # -> Type: pluto_msgs/msg/ControlState (or whatever it is)
ros2 interface show pluto_msgs/msg/ControlState   # -> read the field names
```
Then in `config/fleet.yaml`:
```yaml
ros:
  control_state:
    msg_type: <the Type printed above>
    fields:
      armed:   <path to the armed bool, e.g. armed>
      battery: <path to battery, e.g. battery_voltage>
      battery_unit: volts                 # or percent
      target_x: <e.g. setpoint.x>   target_y: <...>   target_z: <...>
      error_x:  <e.g. error.x or null>  # null -> GUI computes target - pose
```
A path is a dotted attribute chain (`target.x`) or list item (`data[2]`). Use `null` for anything the
message does not contain - the GUI then shows "-" for it instead of guessing.
Restart the bridge after editing.

### Pose topic is not a PoseArray?
`bridge_node.py` → `parse_localization()` (marked `EDIT 2`). It must return
`(index_or_tag_id, x, y, z, yaw_or_None, "index" | "tag")` per detected drone. A worked example for an
AprilTag detection array (matching by tag id) is in the docstring.
The raw pose is turned into the arena frame by `camera.yaml → localization` (`scale`, `swap_xy`,
`invert_x`, `invert_y`, `offset`). If drones appear mirrored or rotated on the GUI arena, fix them there.

## 2. Mission topic (`/gcs/mission`) - published by your planner

One `std_msgs/String` containing JSON. Publish when the mission starts, when it changes, and ideally ~1 Hz.

```json
{
  "name": "Line formation",              // shown in the banner; a NEW name = new mission (clears trails/replan history)
  "kind": "line",                        // "line" | "circle" | anything else (generic icon)
  "state": "running",                    // running | idle | replanning | complete | aborted
  "active_drones": [1, 2, 4],            // who is flying the mission NOW
  "configured_drones": [1, 2, 3, 4],     // who it started with
  "planned": { "1": [[-1.2, -0.9, 1.0], [-1.2, 0.9, 1.0]], "2": [[0, -0.9, 1.2], [0, 0.9, 1.2]], "4": [[1.2, -0.9, 1.0], [1.2, 0.9, 1.0]] },   // metres, arena frame. [x, y] or [x, y, z]; with no z the 3D tab uses the drone's current target height
  "waypoint": { "1": 1, "2": 1, "4": 0 },// optional: index of the next waypoint per drone
  "reason": "Pluto 3 battery critical"   // optional: shown on the replan banner
}
```
**Replanning is detected automatically**: when `active_drones` shrinks (e.g. 4 → 3) the GUI shows
"Replanned 4 → 3 drones", greys out the removed drone and logs an event.

Minimal Python publisher for testing (no planner needed):
```python
import json, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node("mission_test"); pub = n.create_publisher(String, "/gcs/mission", 10)
msg = String(); msg.data = json.dumps({"name": "Line formation", "kind": "line", "state": "running",
    "active_drones": [1,2,3,4], "configured_drones": [1,2,3,4],
    "planned": {str(i): [[-1.2+0.8*(i-1), -0.9], [-1.2+0.8*(i-1), 0.9]] for i in range(1,5)}})
pub.publish(msg); rclpy.spin_once(n, timeout_sec=0.5)
```
No planner topic yet? The Mission tab still works: drones, battery, failsafe chips, actual path and
targets are shown; only the dashed "planned" lines and mission banner stay empty.

## 3. Normalised messages (bridge → backend) - for anyone writing another bridge

| `type` | Fields |
|---|---|
| `control_state` | `drone`, `armed`, `flying`, `mode`, `failsafe`, `battery_v` **or** `battery_pct`, `target{x,y,z}`, `error{x,y,z}`, `rpy{roll,pitch,yaw}` |
| `pose` | `drone`, `x`, `y`, `z`, `yaw` (deg, optional). **Stop sending when the drone is not detected** - "out of camera" = no pose for `camera.pose_timeout_s` |
| `link` | `drone`, `latency_ms`, `rssi`, `ok` (optional - normally produced by the backend ping) |
| `mission` | see above |
| binary frame | JPEG bytes → live camera panel |
| `estop_ack` | `ok`, `detail` |

## 4. How each failsafe chip is decided (`backend/app/services/state.py`, thresholds in `config/thresholds.yaml`)

| Chip | OK | Warning | Failure |
|---|---|---|---|
| Wi-Fi | data < 0.6 s old, ping OK | data > 0.6 s old, ping > 80 ms, or RSSI < -75 dBm | no control_state for 2 s (never connected after 8 s) |
| Battery | > 35 % | ≤ 35 % | ≤ 15 % |
| Camera | pose < 1 s old | - | no pose for 1 s ("Out of camera Ns"); on return the chip reads **Back in camera** for 8 s and an event is logged |
| Controller | reporting normally | - | drone-reported `failsafe` flag, or no telemetry (Offline) |

The drone status badge is `OFFLINE` (no telemetry) → `FAILSAFE` (reported failsafe or armed + critical battery) → `ARMED` → `DISARMED`.
