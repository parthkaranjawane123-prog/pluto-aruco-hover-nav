import asyncio
import json
import os
import uuid
import platform
import socket
import time

from fastapi import APIRouter, Depends, HTTPException, Request
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel

from ..auth.security import current_user, decode_token, make_token, require_role
from ..config import CONFIG_DIR, DATA_DIR, config
from ..storage import db
from ..services import elq, fleet_cfg, maintenance, mission_cfg, procs
from ..websocket.hub import HUBS

router = APIRouter()
STATES = None

_fails: dict[str, list[float]] = {}


def lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((config.gcs.get("router_ip") or "192.168.0.1", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


class Login(BaseModel):
    username: str
    password: str


@router.post("/api/login")
def login(body: Login, request: Request):
    ip = request.client.host if request.client else "?"
    now = time.time()
    recent = [t for t in _fails.get(ip, []) if now - t < 60]
    if len(recent) >= 5:
        raise HTTPException(429, "Too many failed attempts. Wait a minute and try again.")
    u = db.get_user(body.username.strip())
    if not u or not db.verify_password(body.password, u["pw_hash"]):
        _fails[ip] = recent + [now]
        STATES["real"].audit(f"Failed login for '{body.username}' from {ip}", "warn")
        raise HTTPException(401, "Wrong username or password")
    _fails.pop(ip, None)
    STATES["real"].audit(f"{u['username']} ({u['role']}) signed in from {ip}")
    return {"token": make_token(u["username"], u["role"]), "user": {"username": u["username"], "role": u["role"]}}


@router.get("/api/me")
def me(user=Depends(current_user)):
    return {"username": user["sub"], "role": user["role"]}


@router.get("/api/config")
def get_config(source: str = "real", user=Depends(current_user)):
    return config.public(_src(source))


@router.get("/api/events")
def events(limit: int = 300, kind: str | None = None, user=Depends(current_user)):
    return db.recent_events(min(limit, 2000), kind)


@router.get("/api/system")
def system(request: Request, user=Depends(current_user)):
    port = request.url.port or 80
    ip = lan_ip()
    return {
        "host": socket.gethostname(), "lan_ip": ip, "port": port, "url": f"http://{ip}:{port}",
        "router_ip": config.gcs.get("router_ip"), "ssid": config.gcs.get("ssid"),
        "python": platform.python_version(), "os": f"{platform.system()} {platform.release()}",
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "unset"),
        "config_dir": str(CONFIG_DIR), "db_path": str(DATA_DIR / "gcs.db"),
        "ping_enabled": bool(config.gcs.get("ping", {}).get("enabled", True)),
        "commands_enabled": bool(config.gcs.get("commands", {}).get("enabled")),
        "your_ip": request.client.host if request.client else None,
    }


SOURCES = ("real", "sim", "gazebo")


def _src(source: str) -> str:
    if source not in SOURCES:
        raise HTTPException(400, "source must be 'real', 'sim' or 'gazebo'")
    return source


@router.get("/api/mission-config")
def mission_config(source: str = "sim", user=Depends(current_user)):
    totals = {"real": len(config.drones_for("real")), "sim": len(config.drones_for("sim")), "gazebo": config.gazebo_max()}
    return {"default": mission_cfg.load_default(max(totals.values())), "geometry": mission_cfg.geometry(), "totals": totals}


class MissionCfg(BaseModel):
    kind: str
    drones: int | None = None
    spacing_m: float
    radius_m: float
    height_m: float
    amplitude_m: float
    period_s: float
    speed_mps: float
    sep_guard: bool = False


@router.put("/api/mission-config/default")
def save_mission_default(body: MissionCfg, user=Depends(require_role("operator"))):
    cfg, errors = mission_cfg.validate(body.model_dump(), max(len(config.drones_for("sim")), config.gazebo_max()))
    if errors:
        raise HTTPException(422, {"message": "Not saved: fix the highlighted values.", "errors": errors})
    mission_cfg.save_default(cfg)
    STATES["real"].audit(f"Mission default saved by {user['sub']}: {cfg}")
    return {"default": cfg}


ACTIONS = {"start": "Start mission", "hover": "Hover", "resume": "Resume mission", "land": "Emergency land",
           "cutoff": "Emergency cutoff"}


class Command(BaseModel):
    source: str
    action: str
    scope: str = "all"
    mission: MissionCfg | None = None
    confirm: str | None = None
    allow_low_battery: bool = False


@router.post("/api/command")
async def command(body: Command, user=Depends(require_role("operator"))):
    src = _src(body.source)
    st = STATES[src]
    if body.action not in ACTIONS:
        raise HTTPException(400, f"Unknown action {body.action!r}.")
    scopes = [x.strip() for x in body.scope.split(",") if x.strip()] if body.scope != "all" else ["all"]
    if body.scope != "all":
        bad = [x for x in scopes if not any(str(i) == x for i in st.drones)]
        if bad or not scopes:
            raise HTTPException(400, f"No drone with id {', '.join(bad) or body.scope}.")
        if len(scopes) > 1 and body.action not in ("cutoff", "land"):
            raise HTTPException(400, "Only Land and Cutoff take several drones at once.")
    if body.action == "cutoff" and body.confirm != "CUTOFF":
        raise HTTPException(400, "Cutoff needs confirmation: hold the button, then confirm.")
    if src == "real" and elq.enabled():
        return await _elq_command(body, st, user)
    if len(scopes) > 1:
        out = None
        for x in scopes:
            out = await command(body.model_copy(update={"scope": x}), user)
        st.command = {**out, "scope": body.scope, "label": f"{ACTIONS[body.action]} ( drones {body.scope} )"}
        return st.command
    if src == "real" and not config.gcs.get("commands", {}).get("enabled"):
        raise HTTPException(503, "Commands to the real drones are switched off ( fleet.yaml gcs.commands.enabled ). "
                                 "Turn them on only after a drone-side handler is tested ( docs/safety_notes.md ). "
                                 "Rehearse in the Simulation tab meanwhile.")
    mission = None
    if body.action == "start":
        if body.scope != "all":
            raise HTTPException(400, "A mission starts for the whole swarm.")
        if body.mission is None:
            raise HTTPException(400, "Start needs the mission settings.")
        total = 10 if src == "gazebo" else len(config.drones_for(src))
        mission, errors = mission_cfg.validate(body.mission.model_dump(), total)
        if errors:
            raise HTTPException(422, {"message": "Not started: fix the highlighted values.", "errors": errors})
    if mission is not None and src not in ("gazebo", "real"):
        mission["sep_guard"] = False
    label = ACTIONS[body.action] + ("" if body.scope == "all" else f" ( drone {body.scope} )")
    cmd = {"type": "command", "id": uuid.uuid4().hex[:12], "action": body.action, "scope": body.scope,
           "mission": mission, "by": user["sub"]}
    if src == "gazebo" and body.action == "start" and not await _gazebo_ready(mission["drones"]):
        return await _gazebo_prepare_then(cmd, label, user["sub"])
    if not await HUBS[src].send_bridge(cmd):
        what = {"sim": "simulator", "gazebo": "Gazebo ( ROS bridge )", "real": "drones ( ROS bridge )"}[src]
        hint = {"sim": "", "gazebo": " Press Connect to Gazebo first.",
                "real": " Press Connect to all drones first, or use the physical procedure."}[src]
        raise HTTPException(503, f"Not sent: the {what} is not connected.{hint}")
    st.command = {"id": cmd["id"], "action": body.action, "scope": body.scope, "label": label, "t": time.time(),
                  "by": user["sub"], "status": "sent", "detail": ""}
    st.audit(f"{label} sent by {user['sub']} ({src})", "error" if body.action in ("land", "cutoff") else "info")
    return st.command


async def _elq_command(body, st, user):
    label = ACTIONS[body.action]
    names = {str(d.id): d.cfg.get("name") for d in st.drones.values()}
    if body.scope != "all" and body.action not in ("cutoff", "land"):
        raise HTTPException(400, f"{label} is for the whole swarm; Land and Cutoff pick drones.")
    msgs, swarm_told = None, False
    try:
        if body.action == "start":
            if body.mission is None:
                raise HTTPException(400, "Start needs the mission settings.")
            mission, errors = mission_cfg.validate(body.mission.model_dump(), len(config.drones_for("real")))
            if errors:
                raise HTTPException(422, {"message": "Not started: fix the highlighted values.", "errors": errors})
            online = [d.cfg.get("name") for d in st.drones.values() if d.link in ("ok", "weak")]
            fly = elq.pick(mission, online)
            lim = float(config.gcs.get("elq", {}).get("low_battery_v", 3.6))
            by_name = {d.cfg.get("name"): d for d in st.drones.values()}
            low = []
            for n in fly:
                d = by_name[n]
                fresh = d.battery_v is not None and time.time() - (getattr(d, "battery_t", 0) or 0) < 10
                if not fresh or d.battery_v < lim:
                    low.append({"name": n, "v": round(d.battery_v, 2) if fresh else None})
            if low and not body.allow_low_battery:
                raise HTTPException(409, {"code": "LOW_BATTERY", "limit_v": lim, "low": low,
                                          "message": "Low battery: " + ", ".join(
                                              f"{x['name']} {x['v']} V" if x["v"] is not None else f"{x['name']} no reading"
                                              for x in low) + f" ( limit {lim} V )."})
            if low:
                st.audit(f"Low battery accepted by {user['sub']}: {low} ( limit {lim} V )", "warn")
            r = await elq.start_mission(mission, online)
            detail = f"elq_swarm {r['argv']}  ( log {r['log']} )"
        elif body.action in ("hover", "resume"):
            msgs = elq.ctl_msgs("hold" if body.action == "hover" else "resume")
            detail = "every drone holds in place" if body.action == "hover" else "back to the slots, mission restarts"
        elif body.action == "land":
            ids = list(names) if body.scope == "all" else [x.strip() for x in body.scope.split(",") if x.strip()]
            if any(x not in names for x in ids):
                raise HTTPException(400, f"No drone with id {body.scope}.")
            targets = [names[x] for x in ids if body.scope != "all" or names[x] in elq.links_running()]
            msgs = [[f"/{n}/elq/cmd", "land"] for n in targets] * 3
            if not targets and not elq.swarm_running():
                raise HTTPException(409, "Not sent: no fleet drone is connected, so there is nothing to land.")
            label = "Emergency land" if body.scope == "all" else f"Emergency land ( {', '.join(targets)} )"
            detail = f"landing {', '.join(targets)}"
            if body.scope == "all" and elq.swarm_running():
                elq.land()
                swarm_told = True
        else:
            if body.scope == "all":
                targets = sorted(set(elq.links_running()))
                if elq.swarm_running():
                    elq.interrupt(2 - min(1, elq.SWARM["ints"]))
            else:
                ids = [x.strip() for x in body.scope.split(",") if x.strip()]
                if not ids or any(x not in names for x in ids):
                    raise HTTPException(400, f"No drone with id {body.scope}.")
                targets = [names[x] for x in ids]
                label = f"Cutoff ( {', '.join(targets)} )"
            if body.scope == "all":
                targets = sorted(set(targets) | {n for n in names.values() if n})
            msgs = elq.cutoff_msgs(targets)
            detail = f"motors off + disarmed: {', '.join(targets) or 'no drone link running'}"
            if body.scope == "all":
                detail += "; then mission runners killed and links closed ( drones free )"

                async def _free():
                    done = await elq.estop_cleanup()
                    st.audit(f"E-STOP cleanup: stopped {', '.join(done) or 'nothing was running'}", "warn")
                asyncio.create_task(_free())
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    cid = uuid.uuid4().hex[:12]
    if msgs and not await HUBS["real"].send_bridge({"type": "ros_pub", "id": cid, "msgs": msgs, "gap": 0.03}):
        if swarm_told:
            st.audit("Emergency land: ROS bridge down, the mission runner alone was told to land its drones", "error")
            raise HTTPException(503, f"The ROS bridge is down: only the mission's drones ( {', '.join(elq.SWARM['drones'])} ) "
                                     "were told to land. Use the physical procedure for any other.")
        raise HTTPException(503, "Not sent: the drones' ROS bridge is not connected. Press Connect to all drones.")
    st.command = {"id": cid, "action": body.action, "scope": body.scope, "label": label, "t": time.time(),
                  "by": user["sub"], "status": "sent", "detail": detail}
    st.audit(f"{label} by {user['sub']} (elq): {detail}", "error" if body.action in ("land", "cutoff") else "info")
    return st.command


@router.get("/api/elq/status")
def elq_status(user=Depends(current_user)):
    return elq.status()


_fleet_lock = asyncio.Lock()


class FleetRow(BaseModel):
    id: int | None = None
    ip: str
    tag_id: int | None = None


class FleetReq(BaseModel):
    drones: list[FleetRow]


def _fleet_busy() -> str:
    if elq.swarm_running():
        return "a mission is running"
    linked = elq.external_links()
    if linked:
        return f"{', '.join(linked)} linked from a terminal: stop that link first"
    live = [d.cfg["name"] for d in STATES["real"].drones.values() if d.link in ("ok", "weak") and (d.armed or d.flying)]
    if live:
        return f"{', '.join(live)} armed or flying"
    return "a flash or calibration is running" if maintenance.busy() else ""


@router.get("/api/fleet")
def fleet_get(user=Depends(current_user)):
    return {"drones": fleet_cfg.public(), "busy": _fleet_busy()}


@router.put("/api/fleet")
async def fleet_put(body: FleetReq, user=Depends(require_role("operator"))):
    from ..services import camera
    async with _fleet_lock:
        why = _fleet_busy()
        if why:
            raise HTTPException(409, f"Not saved: {why}.")
        before = fleet_cfg.public()
        drones, errors = fleet_cfg.build([r.model_dump() for r in body.drones])
        if errors:
            raise HTTPException(422, {"message": errors.get("fleet", "Not saved: fix the marked drones."), "errors": errors})
        old_tags = fleet_cfg.tag_env()
        relink = await elq.stop_own_links()
        try:
            fleet_cfg.save(drones)
        except (OSError, RuntimeError, StopIteration) as e:
            raise HTTPException(500, f"Not saved: {e}")
        finally:
            if relink:
                elq.AUTO["on"] = True
                asyncio.create_task(elq.connect())
        STATES["real"].set_drones(drones)
        if procs.BRIDGE.running:
            await procs.BRIDGE.restart()
        show = lambda ds: ", ".join(f"{d['name']} {d['ip']} tag {d['tag_id']}" for d in ds)
        STATES["real"].audit(f"Fleet saved by {user['sub']}: {show(drones)} ( was {show(before)} )", "warn")
    await HUBS["real"].broadcast(json.dumps(STATES["real"].init_payload()))
    return {"drones": fleet_cfg.public(), "tags_changed": old_tags != fleet_cfg.tag_env(),
            "camera_follows_fleet": camera.follows_fleet()}


@router.post("/api/sim/restart")
async def sim_restart(user=Depends(require_role("operator"))):
    from ..services.state import FleetState
    await procs.SIM.restart()
    STATES["sim"] = FleetState("sim", persist=False, drones=config.drones_for("sim"))
    STATES["sim"].audit(f"Simulation restarted by {user['sub']}")
    return {"ok": True}


def _bridge(source: str):
    if source not in ("real", "gazebo"):
        raise HTTPException(400, "connect is for 'real' or 'gazebo'")
    return procs.BRIDGE if source == "real" else procs.GAZEBO


@router.post("/api/drones/connect")
async def drones_connect(source: str = "real", user=Depends(require_role("operator"))):
    p = _bridge(source)
    ok, why = procs.sitl_ready() if source == "gazebo" else procs.ros_available()
    if not ok:
        raise HTTPException(503, why)
    if source == "gazebo":
        g = await procs.gazebo_detect()
        if not g["running"]:
            raise HTTPException(503, g["detail"] + " Or press Start Gazebo.")
        n = int(g.get("spawned") or 0) or len(STATES["gazebo"].drones)
        if len(STATES["gazebo"].drones) != n:
            from ..services.state import FleetState
            STATES["gazebo"] = FleetState("gazebo", persist=False, drones=config.drones_for("gazebo", n))
        p.extra_env["PLUTO_GCS_DRONES"] = str(n)
    links = None
    if source == "real" and elq.enabled():
        elq.AUTO["on"] = True
        async with _fleet_lock:
            links = await elq.connect()
        STATES["real"].audit(f"elq links: started {links['started']}, skipped {links['skipped']}, failed {list(links['failed'])}")
    await p.start()
    STATES[source].audit(f"Connect ( {source} ) by {user['sub']}")
    return {**p.status(), "links": links}


@router.post("/api/drones/disconnect")
async def drones_disconnect(source: str = "real", user=Depends(require_role("operator"))):
    p = _bridge(source)
    if source == "real" and elq.enabled():
        try:
            await elq.disconnect()
        except RuntimeError as e:
            raise HTTPException(409, str(e))
    await p.stop()
    STATES[source].audit(f"Disconnected ( {source} ) by {user['sub']}")
    return p.status()


@router.get("/api/gazebo/status")
async def gazebo_status(user=Depends(current_user)):
    return {**(await procs.gazebo_detect()), "bridge": procs.GAZEBO.status(), "launch": procs.LAUNCH.status(),
            "preparing": _gz["task"] is not None and not _gz["task"].done(), "step": _gz["step"]}


_gz = {"task": None, "step": ""}


def _gz_speed() -> float:
    return float(config.gcs.get("gazebo", {}).get("max_speed", 1.1))


async def _gazebo_ready(n: int) -> bool:
    g = await procs.gazebo_detect()
    return bool(g.get("running") and g.get("spawned") == n and HUBS["gazebo"].bridge is not None
                and len(STATES["gazebo"].drones) == n)


async def _gazebo_bring_up(n: int):
    from ..services.state import FleetState
    ok, why = procs.sitl_ready()
    if not ok:
        raise RuntimeError(why)
    g = await procs.gazebo_detect()
    if not (g.get("running") and g.get("spawned") == n):
        _gz["step"] = f"Starting Gazebo with {n} drone{'s' if n != 1 else ''} ( about {int(50 + 2.5 * n)} s )…"
        await procs.GAZEBO.stop()
        await procs.LAUNCH.launch(n, _gz_speed())
        STATES["gazebo"] = FleetState("gazebo", persist=False, drones=config.drones_for("gazebo", n))
        STATES["gazebo"].audit(f"Gazebo launched with {n} drones")
    t0 = time.time()
    while True:
        g = await procs.gazebo_detect()
        if g.get("running") and g.get("spawned") == n and g.get("handler"):
            break
        if procs.LAUNCH.drones == n and not procs.LAUNCH.running and procs.LAUNCH.exit_code is not None:
            raise RuntimeError("Gazebo stopped while starting: " + " | ".join(procs.LAUNCH.tail) if procs.LAUNCH.tail else "Gazebo stopped while starting.")
        if time.time() - t0 > 240:
            raise RuntimeError(f"Gazebo did not come up with {n} drones within 4 minutes ( found {g.get('spawned', 0)} ).")
        if g.get("running") and not g.get("handler"):
            _gz["step"] = "Gazebo is up, but its swarm controller has no /gcs/command handler yet: waiting…"
        await asyncio.sleep(3)
    if len(STATES["gazebo"].drones) != n:
        STATES["gazebo"] = FleetState("gazebo", persist=False, drones=config.drones_for("gazebo", n))
    if HUBS["gazebo"].bridge is None:
        _gz["step"] = "Connecting to Gazebo…"
        await procs.GAZEBO.stop()
        procs.GAZEBO.extra_env["PLUTO_GCS_DRONES"] = str(n)
        await procs.GAZEBO.start()
        t1 = time.time()
        while HUBS["gazebo"].bridge is None:
            if not procs.GAZEBO.running:
                raise RuntimeError("The Gazebo bridge stopped: " + " | ".join(procs.GAZEBO.tail))
            if time.time() - t1 > 40:
                raise RuntimeError("The Gazebo bridge did not connect within 40 s.")
            await asyncio.sleep(1)
    _gz["step"] = ""


async def _gazebo_prepare_then(cmd: dict, label: str, by: str):
    if _gz["task"] is not None and not _gz["task"].done():
        raise HTTPException(409, "Gazebo is already being prepared: wait for it to finish.")
    n = cmd["mission"]["drones"]

    async def run():
        try:
            await _gazebo_bring_up(n)
            await asyncio.sleep(3.0)
            st = STATES["gazebo"]
            if not await HUBS["gazebo"].send_bridge(cmd):
                raise RuntimeError("Gazebo bridge disconnected before the mission could be sent.")
            st.command = {"id": cmd["id"], "action": "start", "scope": "all", "label": label, "t": time.time(),
                          "by": by, "status": "sent", "detail": ""}
            st.audit(f"{label} sent by {by} (gazebo)")
        except Exception as e:
            _gz["step"] = ""
            STATES["gazebo"].command = {"id": cmd["id"], "action": "start", "scope": "all", "label": label,
                                        "t": time.time(), "by": by, "status": "failed", "detail": str(e)}

    STATES["gazebo"].command = {"id": cmd["id"], "action": "start", "scope": "all", "label": label, "t": time.time(),
                                "by": by, "status": "preparing", "detail": f"getting Gazebo ready with {n} drones"}
    _gz["task"] = asyncio.create_task(run())
    return STATES["gazebo"].command


class GazeboLaunchReq(BaseModel):
    drones: int


@router.post("/api/gazebo/launch")
async def gazebo_launch(body: GazeboLaunchReq, user=Depends(require_role("operator"))):
    """Start or restart the Gazebo simulation with N drones."""
    if not 1 <= body.drones <= config.gazebo_max():
        raise HTTPException(400, f"Choose 1 to {config.gazebo_max()} drones.")
    ok, why = procs.sitl_ready()
    if not ok:
        raise HTTPException(503, why)
    if _gz["task"] is not None and not _gz["task"].done():
        raise HTTPException(409, "Gazebo is already being prepared: wait for it to finish.")
    from ..services.state import FleetState
    await procs.GAZEBO.stop()
    await procs.LAUNCH.stop(grace=30.0)
    STATES["gazebo"] = FleetState("gazebo", persist=False, drones=config.drones_for("gazebo", body.drones))

    async def run():
        try:
            await _gazebo_bring_up(body.drones)
        except Exception as e:
            _gz["step"] = f"Failed: {e}"

    _gz["task"] = asyncio.create_task(run())
    STATES["gazebo"].audit(f"Gazebo (re)started with {body.drones} drones by {user['sub']}")
    return {"ok": True, "drones": body.drones}


@router.post("/api/gazebo/stop")
async def gazebo_stop(user=Depends(require_role("operator"))):
    if _gz["task"] is not None and not _gz["task"].done():
        _gz["task"].cancel()
    _gz["step"] = ""
    await procs.GAZEBO.stop()
    await procs.LAUNCH.stop(grace=30.0)
    STATES["gazebo"].audit(f"Gazebo stopped by {user['sub']}")
    return {"ok": True}


_mjob = {"task": None}


@router.get("/api/maint/status")
async def maint_status(scan: bool = False, user=Depends(current_user)):
    out = {"firmware": maintenance.firmware(), "job": maintenance.JOB}
    if scan:
        out["drones"] = await maintenance.scan(STATES["real"])
    return out


class FlashReq(BaseModel):
    drones: list[int]
    confirm: str | None = None
    firmware: str | None = None


@router.post("/api/maint/firmware")
async def maint_firmware(name: str, request: Request, user=Depends(require_role("operator"))):
    """Receive a firmware file uploaded from the browser and store it without flashing."""
    data = bytearray()
    async for part in request.stream():
        data += part
        if len(data) > 1_000_000:
            raise HTTPException(413, "Too large to be a drone firmware.")
    try:
        fw = maintenance.accept_upload(name, bytes(data))
    except ValueError as e:
        raise HTTPException(400, str(e))
    STATES["real"].audit(f"Firmware file {fw['name']} ({fw['sha256']}) chosen by {user['sub']}")
    return fw


@router.post("/api/maint/flash")
async def maint_flash(body: FlashReq, user=Depends(require_role("operator"))):
    if body.confirm != "FLASH":
        raise HTTPException(400, "Flashing needs confirmation.")
    if maintenance.busy():
        raise HTTPException(409, "A flash or calibration is already running.")
    fw = maintenance.chosen(body.firmware) if body.firmware else maintenance.firmware()
    if not fw["ok"]:
        raise HTTPException(503, fw["detail"])
    found = {d["id"]: d for d in await maintenance.scan(STATES["real"])}
    targets, refused = [], []
    for i in body.drones:
        d = found.get(i)
        if d is None:
            raise HTTPException(400, f"No drone with id {i}.")
        (targets if d["ready"] else refused).append(d)
    if refused:
        raise HTTPException(409, "Not flashed: " + "; ".join(f"{d['name']} {d['detail']}" for d in refused))
    if not targets:
        raise HTTPException(400, "No drone selected.")
    st = STATES["real"]
    st.audit(f"Firmware flash of {fw['name']} ({fw['sha256']}) on {', '.join(d['name'] for d in targets)} started by {user['sub']}", "warn")
    _mjob["task"] = asyncio.create_task(maintenance.flash_all(targets, lambda m, lvl="info": STATES["real"].audit(m, lvl), fw))
    return maintenance.JOB


class CalReq(BaseModel):
    drone: int
    kind: str


@router.post("/api/maint/calibrate")
async def maint_calibrate(body: CalReq, user=Depends(require_role("operator"))):
    if body.kind not in ("acc", "gyro"):
        raise HTTPException(400, "kind must be 'acc' or 'gyro'.")
    if maintenance.busy():
        raise HTTPException(409, "A flash or calibration is already running.")
    d = next((x for x in await maintenance.scan(STATES["real"]) if x["id"] == body.drone), None)
    if d is None:
        raise HTTPException(400, f"No drone with id {body.drone}.")
    if not d["ready"]:
        raise HTTPException(409, f"{d['name']}: {d['detail']}.")
    STATES["real"].audit(f"{body.kind} calibration on {d['name']} started by {user['sub']}")
    _mjob["task"] = asyncio.create_task(maintenance.calibrate(d, body.kind, lambda m, lvl="info": STATES["real"].audit(m, lvl)))
    return maintenance.JOB


@router.get("/api/camera/status")
def camera_status(user=Depends(current_user)):
    from ..services import camera
    return camera.status()


@router.post("/api/camera/start")
async def camera_start(restart: bool = False, user=Depends(require_role("operator"))):
    from ..services import camera
    if restart and elq.swarm_running():
        raise HTTPException(409, "A mission is running: the drones land without the camera. Land first.")
    try:
        r = await camera.start(restart)
    except RuntimeError as e:
        raise HTTPException(503, str(e))
    ok, _ = procs.ros_available()
    if ok and not procs.BRIDGE.running:
        await procs.BRIDGE.start()
    STATES["real"].audit(f"Camera pipeline {'restarted' if restart else 'checked / started'} by {user['sub']}")
    return r


class PhoneVideoConfig(BaseModel):
    url: str


@router.put("/api/camera/video")
def set_phone_video(body: PhoneVideoConfig, user=Depends(require_role("operator"))):
    from urllib.parse import urlsplit, urlunsplit
    import yaml
    value = body.url.strip()
    try:
        parts = urlsplit(value)
        if parts.scheme not in ("http", "https") or not parts.hostname or parts.username or parts.password:
            raise ValueError()
        _ = parts.port
    except ValueError:
        raise HTTPException(400, "Enter a valid http:// or https:// camera address")
    value = urlunsplit((parts.scheme, parts.netloc, parts.path if parts.path not in ("", "/") else "/stream", parts.query, ""))
    path = CONFIG_DIR / "camera_live.yaml"
    data = yaml.safe_load(path.read_text()) or {}
    data.setdefault("image", {})["stream_url"] = value
    temporary = path.with_suffix(".yaml.tmp")
    temporary.write_text(yaml.safe_dump(data, sort_keys=False))
    temporary.replace(path)
    config.camera_live = data
    return {"url": value}


@router.get("/video/stream")
async def video_stream(request: Request, source: str = "real", user=Depends(current_user)):
    src = _src(source)
    stream_url = config.camera_for(src).get("image", {}).get("stream_url")
    if stream_url:
        from urllib.request import urlopen
        try:
            upstream = await asyncio.to_thread(urlopen, stream_url, timeout=5)
        except Exception as exc:
            raise HTTPException(503, "Phone video unavailable") from exc
        content_type = upstream.headers.get("Content-Type", "")
        if "multipart/x-mixed-replace" not in content_type.lower():
            upstream.close()
            raise HTTPException(502, "Phone endpoint is not an MJPEG stream")

        async def phone_frames():
            from ..services.phone_overlay import annotate
            buffer = b''
            try:
                while not await request.is_disconnected():
                    chunk = await asyncio.to_thread(upstream.read1, 65536)
                    if not chunk:
                        break
                    buffer += chunk
                    while True:
                        start = buffer.find(b'\xff\xd8')
                        end = buffer.find(b'\xff\xd9', max(start, 0))
                        if start < 0 or end < 0:
                            break
                        jpeg = await asyncio.to_thread(annotate, buffer[start:end+2])
                        buffer = buffer[end+2:]
                        yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n'
                    if len(buffer) > 16000000:
                        buffer = b''
            finally:
                upstream.close()
        return StreamingResponse(phone_frames(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    async def gen():
        seq = -1
        while not await request.is_disconnected():
            st = STATES[src]
            if st.frame is not None and st.frame_seq != seq:
                seq = st.frame_seq
                f = st.frame
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(f)).encode() + b"\r\n\r\n" + f + b"\r\n")
            await asyncio.sleep(0.008)
    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                             headers={"Cache-Control": "no-store"})


@router.get("/video/snapshot")
def video_snapshot(source: str = "real", user=Depends(current_user)):
    st = STATES[_src(source)]
    if st.frame is None:
        raise HTTPException(404, "No frame yet")
    return Response(st.frame, media_type="image/jpeg")


@router.get("/api/runs")
async def runs_list(user=Depends(current_user)):
    from ..services import runs
    return {"runs": await asyncio.to_thread(runs.list_runs)}


@router.get("/api/runs/report")
async def runs_report(id: str, user=Depends(current_user)):
    from ..services import runs
    try:
        return await asyncio.to_thread(runs.report, id)
    except (ValueError, OSError) as e:
        raise HTTPException(404, str(e))


class DeleteRunsRequest(BaseModel):
    ids: list[str]


@router.post("/api/runs/delete")
async def delete_recorded_runs(body: DeleteRunsRequest, user=Depends(require_role("operator"))):
    from ..services import runs
    try:
        return await asyncio.to_thread(runs.delete_runs, body.ids)
    except ValueError as exc:
        raise HTTPException(400, str(exc))
