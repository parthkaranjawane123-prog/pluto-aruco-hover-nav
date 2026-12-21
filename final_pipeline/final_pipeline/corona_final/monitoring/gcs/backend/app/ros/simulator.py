import argparse
import asyncio
import json
import math
import os
import random
import time

import cv2
import numpy as np
from websockets.asyncio.client import connect

from ..config import config
from ..services.mission_cfg import closed_circle
from .coord_label import draw_label

ARENA = config.camera["arena"]
DRONES = config.drones_for("sim")
HOME = config.sim_home()
BACKEND_WS = os.environ.get("PLUTO_GCS_WS", "ws://127.0.0.1:8000/ws/sim")
CLIMB = 0.5
G = 9.81


class SimDrone:
    def __init__(self, cfg, home):
        self.id, self.cfg, self.home = cfg["id"], cfg, home
        self.x, self.y, self.z = home[0], home[1], 0.0
        self.vz = 0.0
        self.yaw = 0.0
        self.armed = False
        self.flying = False
        self.cut = False
        self.mode = "DISARMED"
        self.task = "idle"
        self.batt = 4.15 - 0.02 * self.id
        self.target = (self.x, self.y, 0.0)
        self.slot = None
        self.phase = 0.0
        self.rssi = -48 - 3 * self.id
        self.latency = 6.0


class Sim:
    def __init__(self):
        self.drones = {d["id"]: SimDrone(d, HOME[i % len(HOME)]) for i, d in enumerate(DRONES)}
        self.t = 0.0
        self.mission = None
        self.name, self.kind, self.state = "", "none", "idle"
        self.active = []
        self.planned = {}
        self.wave_t0 = 0.0
        self.dirty = False

    def handle(self, cmd):
        a, scope = cmd.get("action"), cmd.get("scope", "all")
        targets = list(self.drones.values()) if scope == "all" else [self.drones[int(scope)]]
        if a == "start":
            return self.start(cmd["mission"])
        if a == "hover":
            n = 0
            if scope == "all" and self.state in ("takeoff", "transit", "running"):
                self.paused = {"state": self.state, "t": self.t,
                               "tasks": {d.id: (d.task, d.mode) for d in targets if d.flying}}
            for d in targets:
                if d.flying:
                    d.task, d.mode, d.target = "hover", "HOVER", (d.x, d.y, d.z)
                    n += 1
            if scope == "all" and self.state in ("takeoff", "transit", "running"):
                self.state, self.dirty = "hover", True
            return (n > 0), f"{n} drone(s) holding position" if n else "No drone is flying"
        if a == "resume":
            p = getattr(self, "paused", None)
            if not p or self.state != "hover":
                return False, "Nothing to resume: press Hover all during a mission first"
            for i, (task, mode) in p["tasks"].items():
                d = self.drones.get(i)
                if d and d.flying and d.task == "hover":
                    d.task, d.mode = task, mode
            self.wave_t0 += self.t - p["t"]
            self.state, self.dirty, self.paused = p["state"], True, None
            return True, "Mission resumed where it paused"
        if a == "land":
            n = 0
            for d in targets:
                if d.flying:
                    d.task, d.mode, d.target = "land", "LANDING", (d.x, d.y, 0.0)
                    n += 1
            if scope == "all":
                self.state, self.dirty = "landing", True
            elif self.state != "idle":
                self.drop_from_mission(targets)
            return (n > 0), f"{n} drone(s) landing" if n else "No drone is flying"
        if a == "cutoff":
            for d in targets:
                if d.armed or d.flying:
                    d.armed, d.cut, d.task, d.mode = False, True, "fall", "MOTORS CUT"
            if scope == "all":
                self.state, self.dirty = "aborted", True
            else:
                self.drop_from_mission(targets)
            return True, "Motors cut on " + ("all drones" if scope == "all" else f"drone {scope}")
        return False, f"Unknown action {a}"

    def drop_from_mission(self, gone):
        ids = {d.id for d in gone}
        if any(i in self.active for i in ids):
            self.active = [i for i in self.active if i not in ids]
            for i in ids:
                self.planned.pop(str(i), None)
            self.dirty = True

    def start(self, m):
        ready = [d for d in self.drones.values() if not d.cut and d.batt > 3.5]
        if self.state in ("takeoff", "transit", "running"):
            return False, "A mission is already running: hover or land first"
        if not ready:
            return False, "No drone is ready ( motors cut or battery low ): restart the simulation"
        want = int(m.get("drones") or len(ready))
        if want > len(ready):
            return False, f"{want} drones asked for, only {len(ready)} ready ( motors cut or battery low ): restart the simulation or fly fewer"
        ready = sorted(ready, key=lambda d: d.id)[:want]
        m = closed_circle(m)
        self.mission = m
        self.kind = m["kind"]
        self.name = "Line formation" if self.kind == "line" else "Circle formation"
        ready.sort(key=lambda d: (d.x, d.y))
        self.active = [d.id for d in ready]
        n = len(ready)
        h, A, T = m["height_m"], m["amplitude_m"], m["period_s"]
        for i, d in enumerate(ready):
            if self.kind == "line":
                d.slot = ((i - (n - 1) / 2) * m["spacing_m"], 0.0)
                d.phase = 2 * math.pi * i / max(1, n)
            else:
                d.slot = 2 * math.pi * i / n
                d.phase = 2 * math.pi * (d.slot * m["radius_m"] / m["speed_mps"]) / T
            d.armed, d.flying, d.task, d.mode = True, True, "takeoff", "TAKEOFF"
            d.target = (d.x, d.y, h)
        self.planned = {str(d.id): self.plan_for(d, h, A, T) for d in ready}
        self.state, self.dirty = "takeoff", True
        return True, f"{self.name}: {n} drone(s), height {h} m, amplitude {A} m, speed {m['speed_mps']} m/s"

    def slot_xy(self, d, t_wave=0.0):
        m = self.mission
        if self.kind == "line":
            return d.slot
        r = m["radius_m"]
        a = d.slot + (m["speed_mps"] / r) * t_wave
        return (r * math.cos(a), r * math.sin(a))

    def wave_z(self, d, t_wave):
        m = self.mission
        phase = d.phase if self.kind == "circle" else -d.phase
        return m["height_m"] + m["amplitude_m"] * math.sin(2 * math.pi * t_wave / m["period_s"] + phase)

    def plan_for(self, d, h, A, T):
        pts = [(d.x, d.y, 0.0), (d.x, d.y, h)]
        sx, sy = self.slot_xy(d, 0.0)
        pts.append((sx, sy, h))
        duration = max(T, 2 * math.pi * self.mission["radius_m"] / self.mission["speed_mps"]) if self.kind == "circle" else T
        samples = max(64, math.ceil(duration / T * 64))
        for k in range(samples + 1):
            tw = duration * k / samples
            x, y = self.slot_xy(d, tw)
            pts.append((x, y, self.wave_z(d, tw)))
        return [[round(p[0], 3), round(p[1], 3), round(p[2], 3)] for p in pts]

    def step(self, dt):
        self.t += dt
        if self.state in ("takeoff", "transit"):
            self.advance_mission()
        for d in self.drones.values():
            self.move(d, dt)
        if self.state == "landing" and all(not d.flying for d in self.drones.values() if d.id in self.active):
            self.state, self.dirty = "complete", True

    def advance_mission(self):
        act = [self.drones[i] for i in self.active if self.drones[i].flying]
        if not act:
            return
        h = self.mission["height_m"]
        if self.state == "takeoff" and all(abs(d.z - h) < 0.05 for d in act):
            for d in act:
                if d.task == "takeoff":
                    d.task, d.mode = "transit", "TRANSIT"
            self.state, self.dirty = "transit", True
        settled = all(d.task != "transit" or (
            math.dist((d.x, d.y), self.slot_xy(d)) < 0.001
            and abs(d.z - self.wave_z(d, 0.0)) < 0.001) for d in act)
        if self.state == "transit" and settled:
            self.wave_t0 = self.t
            for d in act:
                if d.task == "transit":
                    d.task, d.mode = "wave", "MISSION"
            self.state, self.dirty = "running", True

    def move(self, d: SimDrone, dt):
        m = self.mission
        if d.task == "fall":
            d.vz -= G * dt
            d.z = max(0.0, d.z + d.vz * dt)
            if d.z <= 0.0:
                d.vz, d.flying, d.task = 0.0, False, "idle"
            return
        if d.task == "transit":
            d.target = (*self.slot_xy(d), self.wave_z(d, 0.0))
        elif d.task == "wave":
            tw = self.t - self.wave_t0
            d.target = (*self.slot_xy(d, tw), self.wave_z(d, tw))
        speed = m["speed_mps"] if m else 0.3
        if d.task == "wave" and self.kind == "circle":
            speed *= 1.6
        dx, dy = d.target[0] - d.x, d.target[1] - d.y
        dist = math.hypot(dx, dy)
        if d.flying and dist > 1e-4:
            step = min(dist, speed * dt)
            d.x += dx / dist * step
            d.y += dy / dist * step
            if step > 0.002:
                want = math.degrees(math.atan2(dy, dx))
                d.yaw += ((want - d.yaw + 180) % 360 - 180) * min(1, 3 * dt)
                d.yaw = (d.yaw + 180) % 360 - 180
        if d.flying:
            dz = d.target[2] - d.z
            d.z += dz if d.task == "wave" else max(-CLIMB * dt, min(CLIMB * dt, dz))
            d.batt = max(3.0, d.batt - 0.0011 * dt)
            if d.task == "land" and d.z <= 0.01:
                d.z, d.flying, d.armed, d.task, d.mode = 0.0, False, False, "idle", "DISARMED"
        d.latency = max(3, d.latency + random.gauss(0, 0.6) + (7 - d.latency) * 0.05)

    def mission_msg(self):
        return {"type": "mission", "name": self.name, "kind": self.kind, "state": self.state,
                "active_drones": self.active, "configured_drones": [d for d in self.drones],
                "planned": self.planned, "reason": None, "params": self.mission,
                "waypoint": {str(i): 2 for i in self.active}}

    def frame(self):
        W, H = 800, 480
        img = np.full((H, W, 3), (40, 38, 36), np.uint8)
        for gx in range(0, W, 40):
            cv2.line(img, (gx, 0), (gx, H), (52, 50, 47), 1)
        for gy in range(0, H, 40):
            cv2.line(img, (0, gy), (W, gy), (52, 50, 47), 1)
        ax0, ax1, ay0, ay1 = ARENA["x_min"], ARENA["x_max"], ARENA["y_min"], ARENA["y_max"]
        mg = 30

        def px(x, y):
            return int(mg + (x - ax0) / (ax1 - ax0) * (W - 2 * mg)), int(H - mg - (y - ay0) / (ay1 - ay0) * (H - 2 * mg))

        cv2.rectangle(img, px(ax0, ay1), px(ax1, ay0), (110, 130, 120), 2)
        order = sorted(self.drones.values(), key=lambda q: (q.x, q.y))
        for k, d in enumerate(order):
            u, v = px(d.x, d.y)
            s = 16 + int(d.z * 9)
            cv2.circle(img, (u + 5, v + 7), s, (24, 24, 22), -1)
            cv2.circle(img, (u, v), s, (190, 190, 186), 2)
            cv2.rectangle(img, (u - 10, v - 10), (u + 10, v + 10), (15, 15, 15), -1)
            cv2.rectangle(img, (u - 5, v - 5), (u + 2, v + 2), (235, 235, 235), -1)
            col = tuple(int(d.cfg["color"][i:i + 2], 16) for i in (5, 3, 1))
            cv2.rectangle(img, (u - 13, v - 13), (u + 13, v + 13), (126, 212, 166), 2)
            draw_label(cv2, img, u, v, s, f"P{d.id}", d.x, d.y, d.z, col, below=(k % 2 == 1))
        cv2.putText(img, "SIM CAMERA", (12, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return buf.tobytes()


async def run(speed):
    sim = Sim()
    key = config.gcs.get("bridge_key", "")
    while True:
        try:
            async with connect(f"{BACKEND_WS}?key={key}", max_size=None) as ws:
                print("[sim] connected to", BACKEND_WS, flush=True)
                last = time.time()
                n = 0
                while True:
                    now = time.time()
                    dt = (now - last) * speed
                    last = now
                    sim.step(dt)
                    n += 1
                    for d in sim.drones.values():
                        if n % 2 == 0:
                            await ws.send(json.dumps({
                                "type": "control_state", "drone": d.id, "armed": d.armed, "flying": d.flying,
                                "mode": d.mode, "failsafe": False, "battery_v": d.batt,
                                "target": {"x": d.target[0], "y": d.target[1], "z": d.target[2]},
                                "rpy": {"roll": random.gauss(0, 0.8), "pitch": random.gauss(0, 0.8), "yaw": d.yaw}}))
                        if n % 3 == 0:
                            await ws.send(json.dumps({"type": "pose", "drone": d.id, "x": d.x, "y": d.y,
                                                      "z": d.z, "yaw": d.yaw}))
                        if n % 20 == 0:
                            await ws.send(json.dumps({"type": "link", "drone": d.id, "latency_ms": round(d.latency, 1),
                                                      "rssi": d.rssi + random.randint(-2, 2), "ok": True}))
                    if n % 4 == 0:
                        await ws.send(sim.frame())
                    if (sim.dirty or n % 40 == 0) and sim.name:
                        sim.dirty = False
                        await ws.send(json.dumps(sim.mission_msg()))
                    if n % 20 == 0:
                        await ws.send(json.dumps({"type": "bridge_info", "source": "simulator", "domain": "-"}))
                    try:
                        cmd = json.loads(await asyncio.wait_for(ws.recv(), timeout=0.001))
                        if cmd.get("type") == "command":
                            try:
                                ok, detail = sim.handle(cmd)
                            except Exception as e:
                                ok, detail = False, f"simulator error: {e!r}"
                            print(f"[sim] {cmd.get('action')} {cmd.get('scope')}: {detail}", flush=True)
                            await ws.send(json.dumps({"type": "command_ack", "id": cmd.get("id"), "ok": ok, "detail": detail}))
                    except (asyncio.TimeoutError, TimeoutError):
                        pass
                    await asyncio.sleep(0.025)
        except Exception as e:
            print("[sim] backend not reachable:", repr(e), "- retrying", flush=True)
            await asyncio.sleep(2)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=1.0)
    asyncio.run(run(ap.parse_args().speed))
