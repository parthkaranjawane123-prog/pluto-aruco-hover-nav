# Safety notes

* The GCS is **supervisory**. It never arms, takes off or flies a drone. Logging in cannot arm anything.
* Every alert and failsafe chip is a *monitoring* indication computed on the ground computer from
  telemetry. Flight-critical failsafes (low battery landing, link-loss landing, geofence) must be
  implemented on the drones / flight controller and must keep working with the GCS switched off.
* **Emergency stop** (header button, operator/admin only, confirmation dialog) is **disabled** until you
  set `gcs.estop.enabled: true` in `config/fleet.yaml`. Before enabling:
  1. Decide the exact command, topic, message type and scope (one drone / all) with whoever owns the drone-side handler.
  2. Edit `send_estop()` in `backend/app/ros/bridge_node.py` (default publishes `std_msgs/String "ESTOP:all"`).
  3. Wire a real acknowledgement from the drone side back to `estop_ack`. Until then the GUI only says
     "published", not "executed".
  4. Test in SITL, then on tethered / net-protected hardware.
* A browser command over Wi-Fi **cannot stop a drone that has lost its link**. Keep the physical
  emergency procedure and the onboard failsafes.
* Change the default logins and the `gcs.bridge_key` before using on a shared network. The GUI uses plain
  HTTP on your LAN - do not expose port 8000 to the internet.

## Commands ( added: Live / Simulation / Drones tabs )

The GCS can now send **start mission, hover, emergency land and emergency cutoff**, for the whole swarm or one drone.

* **Simulation tab:** the built-in simulator ( started by the backend, `Restart simulation` resets it ) obeys every
  command. Rehearse here first.
* **Live tab ( real drones ):** `Connect to all drones` starts the ROS 2 bridge ( needs ROS 2 on this computer ).
  Commands go out as one JSON string on `gcs.commands.topic` ( default `/gcs/command`, `std_msgs/String` ):
  `{"id", "action": "start|hover|land|cutoff", "scope": "all" | <drone id>, "mission": {...} | null}`.
  They stay **refused** until `gcs.commands.enabled: true` in `config/fleet.yaml`. Enable only after a drone-side
  handler subscribes to that topic and has been tested in SITL, then on tethered hardware.
* **Cutoff** stops the motors at once: the drone falls. Every cutoff button ( swarm, per drone, and the E-STOP in
  the top bar ) must be **held 1.5 s and then confirmed**, operator / admin only, and the API refuses a cutoff without
  that confirmation.
* Mission settings are checked on the server as well as in the form: spacing below **15 cm** ( or circle neighbours
  closer than 15 cm ) and formations that leave the arena are refused. `Set as default` writes `config/mission.yaml`.
* The command acknowledgement from the real bridge only means **published**, not executed, until the drone side
  answers. A drone that has lost its link gets nothing: keep the physical procedure.
