import collections
import itertools
import math
import time

from ..config import config
from ..storage import db

TRAIL_LEN = 600
DEFAULT_COLORS = ["#4cc9f0", "#a78bfa", "#f472b6", "#e3c9a0", "#5eead4", "#fb923c"]


class Rate:
    def __init__(self, window: float = 3.0):
        self.w = window
        self.ts = collections.deque()

    def tick(self, t: float):
        self.ts.append(t)

    def hz(self, now: float) -> float:
        while self.ts and now - self.ts[0] > self.w:
            self.ts.popleft()
        return round(len(self.ts) / self.w, 1)


class Drone:
    def __init__(self, cfg: dict):
        self.id = cfg["id"]
        cfg.setdefault("color", DEFAULT_COLORS[(cfg["id"] - 1) % len(DEFAULT_COLORS)])
        self.cfg = cfg
        self.armed = None
        self.flying = None
        self.mode = None
        self.failsafe_reported = False
        self.battery_v = None
        self.battery_pct = None
        self.target = None
        self.error = None
        self.rpy = None
        self.pose = None
        self.last_control = None
        self.last_pose = None
        self.latency_ms = None
        self.rssi = None
        self.loss_pct = None
        self.ping_hist = collections.deque(maxlen=10)
        self.control_rate = Rate()
        self.pose_rate = Rate()
        self.trail = collections.deque(maxlen=TRAIL_LEN)
        self.link = "unknown"
        self.batt_level = "unknown"
        self.cam = "unknown"
        self.cam_lost_since = None
        self.cam_recovered_until = 0.0
        self.dev_since = None


class FleetState:
    def __init__(self, source: str = "real", persist: bool = True, drones: list | None = None):
        self.source = source
        self.persist = persist
        self.command = None
        self.t0 = time.time()
        th = config.thresholds
        self.th = th
        self.drones = {d["id"]: Drone(d) for d in (drones if drones is not None else config.drones)}
        self.mission = None
        self.mission_t = None
        self.timer = {"started": None, "ended": None, "total": None}
        self.replans: list = []
        self.active: dict = {}
        self.events = collections.deque(maxlen=500)
        self.pending: list = []
        self._ids = itertools.count(1)
        self.collisions: list = []
        self.estop = None
        self.bridge_connected = False
        self.bridge_source = None
        self.bridge_last = None
        self.bridge_info = {}
        self.frame = None
        self.frame_seq = 0
        self.frame_t = None
        self.video_rate = Rate()
        self.topic_rates = {}
        self.clients = 0
        if persist:
            for ev in db.recent_events(60, kind="event"):
                self.events.append(ev)
        self._ids = itertools.count((self.events[-1]["id"] + 1) if self.events else 1)

    def set_drones(self, cfgs: list):
        old, self.drones = self.drones, {}
        for c in cfgs:
            o = old.get(c["id"])
            self.drones[c["id"]] = o if o is not None and o.cfg == c else Drone(dict(c))
        kept = {i for i, d in self.drones.items() if old.get(i) is d}
        for key in [k for k in self.active if k[1] is not None and k[1] not in kept]:
            del self.active[key]
        self.mission, self.mission_t, self.replans, self.collisions = None, None, [], []
        self.timer = {"started": None, "ended": None, "total": None}
        self.t0 = time.time()

    def _emit(self, level, code, msg, drone=None, kind="event"):
        ev = {"t": time.time(), "level": level, "code": code, "drone": drone, "msg": msg}
        ev["id"] = db.insert_event(ev, kind) if self.persist else next(self._ids)
        if kind == "event":
            self.events.append(ev)
            self.pending.append(ev)
        return ev

    def audit(self, msg, level="info", drone=None):
        self._emit(level, "AUDIT", msg, drone, kind="audit")

    def _raise(self, code, drone, level, msg):
        key = (code, drone)
        if key not in self.active:
            self.active[key] = {"code": code, "drone": drone, "level": level, "msg": msg, "since": time.time()}
            self._emit(level, code, msg, drone)

    def _clear(self, code, drone, msg=None):
        if self.active.pop((code, drone), None) is not None and msg:
            self._emit("info", code + "_CLEAR", msg, drone)

    def _name(self, did):
        return self.drones[did].cfg["name"] if did in self.drones else f"Drone {did}"

    def _topic(self, name, t):
        r = self.topic_rates.setdefault(name, [Rate(), None])
        r[0].tick(t)
        r[1] = t

    def ingest(self, m: dict):
        t = time.time()
        self.bridge_last = t
        kind = m.get("type")
        d = self.drones.get(m.get("drone"))
        if kind == "control_state" and d:
            d.last_control = t
            d.control_rate.tick(t)
            self._topic(d.cfg["control_state_topic"], t)
            for k in ("armed", "flying", "mode"):
                if k in m and m[k] is not None:
                    setattr(d, k, m[k])
            if m.get("flying") is None and isinstance(m.get("mode"), str):
                if m["mode"] in ("TAKEOFF", "FLYING", "LANDING"):
                    d.flying = True
                elif m["mode"] in ("DISARMED", "ARMED"):
                    d.flying = False
            if m.get("failsafe") is not None:
                d.failsafe_reported = bool(m["failsafe"])
            if m.get("battery_v") is not None:
                d.battery_v = float(m["battery_v"])
                b = self.th["battery"]
                d.battery_pct = max(0, min(100, 100 * (d.battery_v - b["empty_v"]) / (b["full_v"] - b["empty_v"])))
            elif m.get("battery_pct") is not None:
                d.battery_pct = float(m["battery_pct"])
                d.battery_v = None
            if m.get("target"):
                d.target = m["target"]
            if m.get("error"):
                d.error = m["error"]
            if m.get("rpy"):
                d.rpy = m["rpy"]
        elif kind == "battery" and d:
            d.battery_v = float(m["battery_v"])
            b = self.th["battery"]
            d.battery_pct = max(0, min(100, 100 * (d.battery_v - b["empty_v"]) / (b["full_v"] - b["empty_v"])))
            d.battery_t = t
        elif kind == "pose" and d:
            d.last_pose = t
            d.pose_rate.tick(t)
            self._topic(d.cfg.get("pose_topic") or config.camera_for(self.source)["localization"]["topic"], t)
            yaw = m.get("yaw")
            if yaw is None and d.rpy and d.rpy.get("yaw") is not None:
                yaw = d.rpy["yaw"]
            d.pose = {"x": m["x"], "y": m["y"], "z": m.get("z", 0.0), "yaw": yaw if yaw is not None else 0.0}
            tr = d.trail
            z = m.get("z", 0.0)
            if not tr or math.dist(tr[-1], (m["x"], m["y"], z)) > 0.01:
                tr.append((round(m["x"], 3), round(m["y"], 3), round(z, 3)))
        elif kind == "link" and d:
            if m.get("latency_ms") is not None:
                d.latency_ms = m["latency_ms"]
            if m.get("rssi") is not None:
                d.rssi = m["rssi"]
            if m.get("ok") is not None:
                d.ping_hist.append(bool(m["ok"]))
                d.loss_pct = round(100 * (1 - sum(d.ping_hist) / len(d.ping_hist)))
            if m.get("loss_pct") is not None:
                d.loss_pct = m["loss_pct"]
        elif kind == "mission":
            self._topic(config.fleet["ros"]["mission"]["topic"], t)
            self._ingest_mission(m, t)
        elif kind == "estop_ack":
            if self.estop:
                self.estop.update(status="acknowledged" if m.get("ok") else "failed",
                                  detail=m.get("detail", ""), ack_t=t)
                self._emit("warn" if m.get("ok") else "error", "ESTOP_ACK",
                           f"Emergency stop {'acknowledged' if m.get('ok') else 'FAILED'}: {m.get('detail', '')}")
        elif kind == "command_ack":
            c = self.command
            if c and c.get("id") == m.get("id"):
                c.update(status="acknowledged" if m.get("ok") else "failed", detail=m.get("detail", ""), ack_t=t)
                self._emit("info" if m.get("ok") else "error", "COMMAND_ACK",
                           f"{c['label']} {'acknowledged' if m.get('ok') else 'FAILED'}: {m.get('detail', '')}")
        elif kind == "bridge_info":
            self.bridge_source = m.get("source")
            self.bridge_info = {k: v for k, v in m.items() if k != "type"}

    def _ingest_mission(self, m, t):
        prev = self.mission
        self.mission_t = t
        new_active = sorted(m.get("active_drones") or [])
        configured = sorted(m.get("configured_drones") or list(self.drones))
        m["active_drones"], m["configured_drones"] = new_active, configured
        if prev is None or prev.get("name") != m.get("name"):
            self.replans = []
            for dr in self.drones.values():
                dr.trail.clear()
            self._emit("info", "MISSION", f"Mission started: {m.get('name', '?')} with {len(new_active)} drone(s)")
        elif prev["active_drones"] != new_active:
            a, b = len(prev["active_drones"]), len(new_active)
            gone = [self._name(i) for i in prev["active_drones"] if i not in new_active]
            reason = m.get("reason") or (f"{', '.join(gone)} removed from mission" if gone else "plan updated")
            rp = {"t": t, "from": a, "to": b, "reason": reason}
            self.replans.append(rp)
            self._emit("warn", "REPLAN", f"Mission replanned {a} → {b} drones: {reason}")
        was = prev.get("state") if prev is not None and prev.get("name") == m.get("name") else None
        if m.get("state") == "running" and was != "running":
            self.timer = {"started": t, "ended": None, "total": m.get("duration_s")}
        elif m.get("state") in ("complete", "aborted") and self.timer["started"] and not self.timer["ended"]:
            self.timer["ended"] = t
        if prev is not None and prev.get("state") != m.get("state") and m.get("state") in ("complete", "aborted"):
            self._emit("info", "MISSION", f"Mission {m.get('state')}: {m.get('name')}")
        self.mission = m

    def ingest_frame(self, jpeg: bytes):
        t = time.time()
        self.frame, self.frame_t = jpeg, t
        self.frame_seq += 1
        self.video_rate.tick(t)
        self._topic(config.camera_for(self.source)["image"]["topic"], t)

    def set_bridge(self, connected: bool):
        if connected != self.bridge_connected:
            self.bridge_connected = connected
            if connected:
                self._clear("BRIDGE", None, "ROS bridge connected")
            else:
                self._raise("BRIDGE", None, "error", "ROS bridge disconnected - telemetry is stale")

    def tick(self):
        now = time.time()
        th = self.th
        L, B, C = th["link"], th["battery"], th["camera"]
        for d in self.drones.values():
            nm = self._name(d.id)
            age = None if d.last_control is None else now - d.last_control
            if age is None:
                link = "lost" if now - self.t0 > L["startup_grace_s"] else "unknown"
            elif age > L["lost_after_s"]:
                link = "lost"
            elif len(getattr(d, "ping_hist", None) or []) >= 3 and not any(list(d.ping_hist)[-3:]):
                link = "lost"
            elif (age > L["weak_after_s"] or (d.latency_ms or 0) > L["weak_latency_ms"]
                  or (d.rssi is not None and d.rssi < L["weak_rssi_dbm"])):
                link = "weak"
            else:
                link = "ok"
            d.link = link
            if link == "lost":
                self._clear("WIFI_WEAK", d.id)
                self._raise("WIFI_LOST", d.id, "error",
                            f"{nm}: Wi-Fi / telemetry LOST" + ("" if age is None else f" ({age:.1f}s without data)"))
            elif link == "weak":
                self._clear("WIFI_LOST", d.id, f"{nm}: telemetry restored")
                self._raise("WIFI_WEAK", d.id, "warn", f"{nm}: weak Wi-Fi link")
            elif link == "ok":
                self._clear("WIFI_LOST", d.id, f"{nm}: telemetry restored")
                self._clear("WIFI_WEAK", d.id, f"{nm}: Wi-Fi link back to normal")

            p = d.battery_pct
            lvl = "unknown" if p is None else "critical" if p <= B["critical_pct"] else "low" if p <= B["low_pct"] else "ok"
            d.batt_level = lvl
            if lvl == "critical":
                self._clear("BATT_LOW", d.id)
                self._raise("BATT_CRIT", d.id, "error", f"{nm}: battery CRITICAL ({p:.0f}%)")
            elif lvl == "low":
                self._clear("BATT_CRIT", d.id)
                self._raise("BATT_LOW", d.id, "warn", f"{nm}: battery low ({p:.0f}%)")
            else:
                self._clear("BATT_CRIT", d.id)
                self._clear("BATT_LOW", d.id)

            if d.last_pose is None:
                cam = "unknown"
            elif now - d.last_pose > C["pose_timeout_s"]:
                cam = "out"
            else:
                cam = "in"
            if cam == "out" and d.cam != "out":
                d.cam_lost_since = now
                self._raise("CAM_OUT", d.id, "warn", f"{nm}: left camera view (tag lost)")
            if cam == "in" and d.cam == "out":
                lost = now - (d.cam_lost_since or now)
                d.cam_recovered_until = now + C["recovered_banner_s"]
                self._clear("CAM_OUT", d.id, f"{nm}: back in camera view after {lost:.1f}s")
            d.cam = cam

            err = self._err_norm(d)
            T = th["tracking"]
            if err is not None and err > T["deviation_warn_m"] and d.armed:
                d.dev_since = d.dev_since or now
                if now - d.dev_since > T["deviation_hold_s"]:
                    self._raise("DEVIATION", d.id, "warn", f"{nm}: off trajectory by {err:.2f} m")
            else:
                d.dev_since = None
                self._clear("DEVIATION", d.id, f"{nm}: tracking error back in tolerance")

            if d.failsafe_reported:
                self._raise("FAILSAFE", d.id, "error", f"{nm}: FAILSAFE reported by drone")
            else:
                self._clear("FAILSAFE", d.id, f"{nm}: failsafe cleared")

        Cl = th["collision"]
        seen = [d for d in self.drones.values() if d.cam == "in" and d.pose]
        cols = []
        for i in range(len(seen)):
            for j in range(i + 1, len(seen)):
                a, b = seen[i].pose, seen[j].pose
                dist = math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
                if dist < Cl["warn_m"]:
                    cols.append({"a": seen[i].id, "b": seen[j].id, "dist": round(dist, 2),
                                 "level": "error" if dist < Cl["critical_m"] else "warn"})
        self.collisions = cols
        live = set()
        for c in cols:
            a, b = min(c["a"], c["b"]), max(c["a"], c["b"])
            live.add(f"COLLISION_{a}_{b}")
            self._raise(f"COLLISION_{a}_{b}", None, c["level"],
                        f"Collision risk {self._name(a)} / {self._name(b)}: {c['dist']} m")
        for key in [k for k in self.active if k[0].startswith("COLLISION_")]:
            if key[0] not in live:
                _, a, b = key[0].split("_")
                self._clear(key[0], None, f"Separation restored {self._name(int(a))} / {self._name(int(b))}")

        V = th["video"]
        if self.frame_t is not None:
            if now - self.frame_t > V["stale_after_s"]:
                self._raise("VIDEO", None, "warn", "Camera stream stalled")
            else:
                self._clear("VIDEO", None, "Camera stream restored")

    @staticmethod
    def _err_norm(d: Drone):
        if d.error and d.error.get("x") is not None:
            return math.sqrt(sum((d.error.get(k) or 0) ** 2 for k in "xyz"))
        if d.target and d.pose:
            return math.sqrt((d.target["x"] - d.pose["x"]) ** 2 + (d.target["y"] - d.pose["y"]) ** 2
                             + ((d.target.get("z") or 0) - d.pose["z"]) ** 2)
        return None

    def drain_events(self):
        ev, self.pending = self.pending, []
        return ev

    def _drone_json(self, d: Drone, now: float, active_ids):
        age = None if d.last_control is None else round(now - d.last_control, 2)
        pose_age = None if d.last_pose is None else round(now - d.last_pose, 2)
        recovered = d.cam == "in" and now < d.cam_recovered_until
        status = ("OFFLINE" if d.link in ("lost", "unknown") else
                  "FAILSAFE" if (d.failsafe_reported or d.batt_level == "critical" and d.armed) else
                  "ARMED" if d.armed else "DISARMED" if d.armed is not None else "UNKNOWN")
        cam_fs = "recovered" if recovered else {"in": "ok", "out": "lost"}.get(d.cam, "unknown")
        err = self._err_norm(d)
        e = d.error if d.error and d.error.get("x") is not None else (
            {k: round(d.target[k] - d.pose[k], 3) for k in "xyz"} if d.target and d.pose and d.target.get("z") is not None else None)
        return {
            "id": d.id, "name": d.cfg["name"], "ip": d.cfg["ip"], "color": d.cfg["color"],
            "tag_id": d.cfg.get("tag_id"), "topic": d.cfg["control_state_topic"],
            "in_mission": (d.id in active_ids) if active_ids is not None else True,
            "armed": d.armed, "flying": d.flying, "mode": d.mode, "status": status,
            "failsafe_reported": d.failsafe_reported,
            "battery": {"v": None if d.battery_v is None else round(d.battery_v, 2),
                        "pct": None if d.battery_pct is None else round(d.battery_pct), "level": d.batt_level},
            "link": {"state": d.link, "age": age, "latency_ms": d.latency_ms, "rssi": d.rssi, "loss": d.loss_pct},
            "camera": {"state": {"in": "in_view", "out": "out_of_view"}.get(d.cam, "unknown"), "age": pose_age,
                       "lost_for": round(now - d.cam_lost_since, 1) if d.cam == "out" and d.cam_lost_since else None,
                       "recovered": recovered},
            "pose": d.pose, "target": d.target,
            "error": None if err is None else {**(e or {}), "norm": round(err, 3)},
            "rates": {"control_hz": d.control_rate.hz(now), "pose_hz": d.pose_rate.hz(now)},
            "failsafes": {
                "wifi": d.link,
                "battery": d.batt_level,
                "camera": cam_fs,
                "controller": "failsafe" if status == "FAILSAFE" else "offline" if status == "OFFLINE" else "ok",
            },
        }

    def _timer(self, now):
        start, end, total = self.timer["started"], self.timer["ended"], self.timer.get("total")
        if self.source == "real":
            try:
                from . import elq
                lt = elq.timer() if elq.enabled() else None
            except Exception:
                lt = None
            if lt:
                start, total = lt["start"], lt["end"] - lt["start"]
                end = min(now, lt["end"]) if lt["done"] else None
        if not start:
            return {"running": False, "elapsed_s": None, "remaining_s": None, "total_s": None, "starts_in_s": None}
        el = max(0.0, (end or now) - start)
        return {"running": end is None, "elapsed_s": round(el, 1), "total_s": round(total, 1) if total else None,
                "remaining_s": round(max(0.0, total - el), 1) if total else None,
                "starts_in_s": round(start - now, 1) if start > now and end is None else None}

    def snapshot(self):
        now = time.time()
        ms = self.mission
        active_ids = ms["active_drones"] if ms and ms.get("active_drones") else None
        mission = {"name": "No mission", "kind": "none", "state": "idle", "active_drones": [],
                   "configured_drones": list(self.drones), "planned": {}, "replans": []}
        if ms:
            mission = {**ms, "replans": self.replans, "age": round(now - self.mission_t, 1)}
        mission["timer"] = self._timer(now)
        topics = [{"name": n, "hz": r[0].hz(now), "age": round(now - r[1], 1) if r[1] else None}
                  for n, r in sorted(self.topic_rates.items())]
        for name in [config.fleet["ros"]["mission"]["topic"], config.camera_for(self.source)["localization"]["topic"], config.camera_for(self.source)["image"]["topic"]]:
            if name not in self.topic_rates:
                topics.append({"name": name, "hz": 0, "age": None})
        return {
            "type": "snapshot", "t": now, "source": self.source, "command": self.command,
            "drones": [self._drone_json(d, now, active_ids) for d in self.drones.values()],
            "mission": mission,
            "collisions": self.collisions,
            "alerts": sorted(self.active.values(), key=lambda a: (a["level"] != "error", -a["since"])),
            "video": {"has_frame": self.frame is not None,
                      "age": None if self.frame_t is None else round(now - self.frame_t, 2),
                      "fps": self.video_rate.hz(now)},
            "bridge": {"connected": self.bridge_connected, "source": self.bridge_source,
                       "age": None if self.bridge_last is None else round(now - self.bridge_last, 1),
                       **self.bridge_info},
            "topics": topics, "estop": self.estop, "clients": self.clients,
            "uptime": round(now - self.t0),
        }

    def init_payload(self):
        return {"type": "init", "config": config.public(self.source, len(self.drones) if self.source == "gazebo" else None),
                "trails": {i: list(d.trail) for i, d in self.drones.items()},
                "events": list(self.events)[-200:]}
