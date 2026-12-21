import asyncio
import json
from contextlib import asynccontextmanager

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from .api import routes
from .auth.security import decode_token
from .config import FRONTEND_DIST, config
from .services import elq, pinger, procs
from .services.state import FleetState
from .storage import db
from .websocket.hub import HUBS

db.init()
STATES = {"real": FleetState("real"), "sim": FleetState("sim", persist=False, drones=config.drones_for("sim")),
          "gazebo": FleetState("gazebo", persist=False, drones=config.drones_for("gazebo"))}
PROCS = {"real": procs.BRIDGE, "sim": procs.SIM, "gazebo": procs.GAZEBO}
routes.STATES = STATES


def proc_status(src: str) -> dict:
    p = PROCS[src]
    return {**p.status(), "name": p.name}


async def loop():
    while True:
        for src, hub in HUBS.items():
            st = STATES[src]
            try:
                st.tick()
                for ev in st.drain_events():
                    await hub.broadcast(json.dumps({"type": "event", "event": ev}))
                if hub.clients:
                    st.clients = len(hub.clients)
                    snap = st.snapshot()
                    snap["process"] = proc_status(src)
                    snap["commands_enabled"] = src in ("sim", "gazebo") or bool(config.gcs.get("commands", {}).get("enabled")) or (src == "real" and elq.enabled())
                    if src == "real" and elq.enabled():
                        snap["elq"] = elq.status()
                    await hub.broadcast(json.dumps(snap))
            except Exception as e:
                print(f"[loop {src}]", repr(e))
        await asyncio.sleep(0.1)


def _stop_leftovers():
    import os
    import signal
    me = f":{procs.PORT}/ws/".encode()
    for pid in os.listdir("/proc") if os.path.isdir("/proc") else []:
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            cmd = open(f"/proc/{pid}/cmdline", "rb").read()
            if b"app.ros.simulator" not in cmd and b"app.ros.bridge_node" not in cmd:
                continue
            if me in open(f"/proc/{pid}/environ", "rb").read():
                os.kill(int(pid), signal.SIGTERM)
                print(f"[gcs] stopped a leftover {cmd.split(chr(0).encode())[-1].decode()} ( pid {pid} )")
        except (OSError, ValueError):
            pass


@asynccontextmanager
async def lifespan(app):
    _stop_leftovers()
    tasks = [asyncio.create_task(loop()), asyncio.create_task(pinger.run(STATES["real"])),
             asyncio.create_task(elq.auto_loop(STATES["real"]))]
    if config.gcs.get("sim", {}).get("autostart", True):
        await procs.SIM.start()
    if procs.ros_available()[0]:
        await procs.BRIDGE.start()
    yield
    for t in tasks:
        t.cancel()
    await procs.SIM.stop()
    await procs.BRIDGE.stop()
    if not elq.swarm_running():
        for p in elq.LINKS.values():
            await p.stop(grace=6.0)
    await procs.GAZEBO.stop()
    await procs.LAUNCH.stop(grace=20.0)


app = FastAPI(title="Pluto GCS", lifespan=lifespan)
app.include_router(routes.router)


@app.websocket("/ws")
async def browser_ws(ws: WebSocket):
    if not decode_token(ws.query_params.get("token")):
        await ws.accept()
        await ws.close(code=4401)
        return
    src = ws.query_params.get("source", "real")
    if src not in HUBS:
        await ws.close(code=4400)
        return
    await ws.accept()
    hub = HUBS[src]
    hub.clients.add(ws)
    await ws.send_text(json.dumps(STATES[src].init_payload()))
    try:
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        hub.clients.discard(ws)


async def _bridge_session(ws: WebSocket, src: str):
    if ws.query_params.get("key") != config.gcs.get("bridge_key"):
        await ws.close(code=4403)
        return
    await ws.accept()
    hub = HUBS[src]
    hub.bridge = ws
    STATES[src].set_bridge(True)
    try:
        while True:
            msg = await ws.receive()
            if msg["type"] == "websocket.disconnect":
                break
            st = STATES[src]
            if msg.get("bytes"):
                st.ingest_frame(msg["bytes"])
            elif msg.get("text"):
                try:
                    st.ingest(json.loads(msg["text"]))
                except Exception as e:
                    print(f"[{src} bridge] bad message:", repr(e))
    except WebSocketDisconnect:
        pass
    finally:
        if hub.bridge is ws:
            hub.bridge = None
        STATES[src].set_bridge(False)


@app.websocket("/ws/bridge")
async def bridge_ws(ws: WebSocket):
    await _bridge_session(ws, "real")


@app.websocket("/ws/sim")
async def sim_ws(ws: WebSocket):
    await _bridge_session(ws, "sim")


@app.websocket("/ws/gazebo")
async def gazebo_ws(ws: WebSocket):
    await _bridge_session(ws, "gazebo")


if FRONTEND_DIST.exists():
    app.mount("/assets", StaticFiles(directory=FRONTEND_DIST / "assets"), name="assets")

    @app.get("/{path:path}")
    def spa(path: str):
        f = FRONTEND_DIST / path
        if path and f.is_file() and FRONTEND_DIST in f.resolve().parents:
            return FileResponse(f)
        return FileResponse(FRONTEND_DIST / "index.html", headers={"Cache-Control": "no-store"})
else:
    @app.get("/")
    def no_ui():
        return {"detail": "Frontend not built. Run `npm install && npm run build` in frontend/ (or use `npm run dev`)."}
