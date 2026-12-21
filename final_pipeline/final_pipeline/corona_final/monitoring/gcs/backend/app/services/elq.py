import asyncio
import os
import signal
import time
from pathlib import Path

from ..config import config, BACKEND_DIR
from . import maintenance
from .procs import Proc

PY = "/usr/bin/python3"


def ecfg() -> dict:
    return config.gcs.get("elq", {})


def enabled() -> bool:
    return bool(ecfg().get("enabled"))


def _dir(kind: str | None = None) -> Path:
    d = (ecfg().get("dirs") or {}).get(kind) if kind else None
    return (BACKEND_DIR / Path(os.path.expanduser(d or ecfg().get("dir", "../../..")))).resolve()


def _opt_dir(key: str, default: Path) -> Path:
    v = ecfg().get(key)
    return (BACKEND_DIR / Path(os.path.expanduser(v))).resolve() if v else default


def _link_dir() -> Path:
    return _opt_dir("host_dir", _dir() / "host")


def _mission_dir(kind: str | None = None) -> Path:
    return _opt_dir("mission_dir", _dir(kind) / "host")


def _cfg_dir() -> Path:
    return _opt_dir("config_dir", _dir())


def _host_file(name: str) -> Path:
    for h in [_link_dir()] + [(BACKEND_DIR / Path(os.path.expanduser(p))).resolve() for p in ecfg().get("extra_host", [])]:
        if (h / name).is_file():
            return h / name
    return _link_dir() / name


def _logdir() -> Path:
    d = (BACKEND_DIR / Path(os.path.expanduser(ecfg()["log_dir"]))).resolve() if ecfg().get("log_dir") else _dir() / "logs"
    d.mkdir(parents=True, exist_ok=True)
    return d


LINKS: dict[str, Proc] = {}
SWARM = {"proc": None, "ints": 0, "drones": [], "log": None, "started": None}


def fleet_names() -> set:
    return {d.get("name") for d in config.drones_for("real")}


def _link_pids() -> list:
    import re
    fleet, out = fleet_names(), []
    for pid in _pids(f"{_link_dir()}/elq_link.py"):
        try:
            argv = open(f"/proc/{pid}/cmdline", "rb").read().decode(errors="replace").split("\0")
        except OSError:
            continue
        for x in argv:
            m = re.search(r"config_(\w+)\.yaml$", x)
            if m and m.group(1) in fleet:
                out.append((pid, m.group(1)))
                break
    return out


def external_links() -> list:
    return sorted({n for _, n in _link_pids() if not (n in LINKS and LINKS[n].running)})


def links_running() -> list:
    fleet = fleet_names()
    return [n for n, p in LINKS.items() if p.running and n in fleet] + external_links()


def _link_config(x: dict) -> Path:
    import yaml
    from ..config import DATA_DIR
    own = _cfg_dir() / f"config_{x['name']}.yaml"
    if not own.is_file() and (_dir() / "config" / own.name).is_file():
        own = _dir() / "config" / own.name
    c = (yaml.safe_load(own.read_text()) or {}) if own.is_file() else {}
    if (c.get("drone") or {}).get("ip") == x["ip"]:
        return own
    c["drone"] = {"port": 23, **(c.get("drone") or {}), "name": x["name"], "ip": x["ip"]}
    c["elq"] = {"drone_id": x["id"], **(c.get("elq") or {})}
    out = DATA_DIR / "links" / own.name
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(c, sort_keys=False))
    return out.resolve()


def swarm_running() -> bool:
    p = SWARM["proc"]
    return p is not None and p.running


def _is_elq_link(detail: str) -> bool:
    import re
    m = re.search(r"pid (\d+)", detail or "")
    try:
        return bool(m) and b"elq_link.py" in open(f"/proc/{m.group(1)}/cmdline", "rb").read()
    except OSError:
        return False


_CONNECT_LOCK = asyncio.Lock()


async def connect() -> dict:
    async with _CONNECT_LOCK:
        return await _connect()


async def _connect() -> dict:
    d = _dir()
    found = await maintenance.scan(None)
    started, skipped, held = [], [], []
    for x in found:
        name = x["name"]
        if name in LINKS and LINKS[name].running:
            continue
        if not x["visible"]:
            skipped.append(f"{name} not answering")
            continue
        if x["busy"]:
            if _is_elq_link(x["detail"]):
                held.append(name)
            skipped.append(f"{name} {x['detail']}")
            continue
        cfg = _link_config(x)
        argv = [PY, "-u", str(_link_dir() / "elq_link.py"), str(cfg)] + list(ecfg().get("link_args", [])) \
            + ["--log-dir", str(_logdir())]
        argv = [os.path.expanduser(a) if a.startswith("~") else a for a in argv]
        argv = [str(d / a) if a.endswith(".yaml") and not a.startswith("/") and a != str(cfg) else a for a in argv]
        p = Proc(f"elq_link {name}", None, None, cmd=argv)
        await p.start()
        LINKS[name] = p
        started.append(name)
    if started:
        await asyncio.sleep(2.0)
    dead = [n for n in started if not LINKS[n].running]
    await _ensure_viz(sorted({n for n in links_running() + held if n not in dead}))
    return {"started": [n for n in started if n not in dead], "failed": {n: list(LINKS[n].tail) for n in dead},
            "skipped": skipped, "running": links_running()}


VIZ = {"proc": None}


async def _ensure_viz(names: list):
    import subprocess
    if not names:
        return
    out = subprocess.run(["pgrep", "-af", "elq_viz_bridge.py"], capture_output=True, text=True).stdout
    if out.strip() and all(n in out for n in names):
        return
    if VIZ["proc"] is not None and VIZ["proc"].running:
        await VIZ["proc"].stop()
    p = Proc("elq_viz_bridge", None, None, cmd=[PY, "-u", str(_host_file("elq_viz_bridge.py")), ",".join(sorted(names))])
    await p.start()
    VIZ["proc"] = p


AUTO = {"on": True}


async def auto_loop(state=None):
    if not enabled() or not ecfg().get("auto_connect", True):
        return
    if os.environ.get("PLUTO_GCS_PING") == "0":
        return
    every = float(ecfg().get("auto_connect_s", 5))
    while True:
        try:
            if AUTO["on"] and not swarm_running():
                r = await connect()
                if r["started"] and state is not None:
                    state.audit(f"elq links auto-started: {r['started']}")
        except Exception as e:
            print(f"[elq auto-connect] {e}")
        await asyncio.sleep(every)


async def stop_own_links() -> list:
    if swarm_running():
        raise RuntimeError("A mission is running.")
    own = [n for n, p in LINKS.items() if p.running]
    await asyncio.gather(*(LINKS[n].stop(grace=6.0) for n in own))
    return own


async def disconnect():
    if swarm_running():
        raise RuntimeError("A mission is running: land first ( Emergency land ).")
    AUTO["on"] = False
    await asyncio.gather(*(p.stop(grace=6.0) for p in LINKS.values()))


def pick(m: dict, online: list) -> list:
    linked = links_running()
    if not linked:
        raise RuntimeError("No drone link is running: press Connect to all drones first.")
    num = lambda s: int("".join(c for c in s if c.isdigit()) or 0)
    names = sorted((n for n in linked if n in online), key=num)
    if len(names) < int(m["drones"]):
        off = sorted((n for n in linked if n not in online), key=num)
        raise RuntimeError(f"The mission asks for {m['drones']} drone(s); online with a link: {', '.join(names) or 'none'}"
                           + (f" ( link running but drone off / not answering: {', '.join(off)} )" if off else "") + ".")
    return names[: int(m["drones"])]


_mission_start_lock = asyncio.Lock()


async def start_mission(m: dict, online: list) -> dict:
    async with _mission_start_lock:
        return await _start_mission(m, online)


async def _start_mission(m: dict, online: list) -> dict:
    if swarm_running():
        raise RuntimeError("A mission is already running.")
    linked = links_running()
    if not linked:
        raise RuntimeError("No drone link is running: press Connect to all drones first.")
    num = lambda s: int("".join(c for c in s if c.isdigit()) or 0)
    names = sorted((n for n in linked if n in online), key=num)
    if len(names) < int(m["drones"]):
        off = sorted((n for n in linked if n not in online), key=num)
        raise RuntimeError(f"The mission asks for {m['drones']} drone(s); online with a link: {', '.join(names) or 'none'}"
                           + (f" ( link running but drone off / not answering: {', '.join(off)} )" if off else "") + ".")
    from .mission_cfg import closed_circle
    m = closed_circle(m)
    names = names[: int(m["drones"])]
    a = ["--formation", m["kind"], "--height", f"{m['height_m']:.2f}", "--amp", f"{m['amplitude_m']:.3f}",
         "--freq", str(1.0 / float(m['period_s'])), "--speed", f"{m['speed_mps']:.3f}"]
    if m["kind"] == "circle":
        a += ["--radius", str(m['radius_m'])]
    else:
        a += ["--spacing", f"{m['spacing_m']:.2f}"]
    from .mission_cfg import MIN_SPACING
    a += ["--sep-guard", "on" if m.get("sep_guard") is True else "off", "--sep-floor", f"{MIN_SPACING:.3f}"]
    a += list(ecfg().get("swarm_args", []))
    a += list((ecfg().get("swarm_args_by_kind") or {}).get(m["kind"], []))
    log = _logdir() / f"fly_gcs_{m['kind']}_{len(names)}d_{time.strftime('%Y%m%d_%H%M%S')}.txt"
    from ..config import BACKEND_DIR
    argv = [PY, "-u", str(BACKEND_DIR / "tools" / "elq_swarm_gcs.py"), ",".join(names)] + a
    log.write_text("# " + " ".join(argv) + "\n")
    p = Proc("elq_swarm", None, None, cmd=argv, extra_env={"ELQ_HOST": str(_mission_dir(m["kind"]))})
    p.tail = __import__("collections").deque(maxlen=40)
    p.logfile = str(log)
    await p.start()
    SWARM.update(proc=p, timer=None, ints=0, drones=names, log=str(log), started=time.time())
    return {"drones": names, "argv": " ".join(argv[2:]), "log": str(log)}


def land() -> str:
    p = SWARM["proc"]
    if p is None or not p.running:
        raise RuntimeError("No mission is running.")
    if SWARM["ints"] >= 1:
        return "already landing ( Land sends one Ctrl-C only; motors off = Cutoff / E-STOP )"
    os.killpg(p.p.pid, signal.SIGINT)
    SWARM["ints"] = 1
    return "landing all"


def interrupt(times: int = 1) -> str:
    p = SWARM["proc"]
    if p is None or not p.running:
        raise RuntimeError("No mission is running.")
    for k in range(times):
        if k:
            time.sleep(0.3)
        os.killpg(p.p.pid, signal.SIGINT)
        SWARM["ints"] += 1
    return "motors off" if SWARM["ints"] >= 2 else "landing all"


def status() -> dict:
    p = SWARM["proc"]
    return {"enabled": enabled(), "links": {n: p.status() for n, p in LINKS.items()}, "external_links": external_links(),
            "swarm": None if p is None else {**p.status(), "drones": SWARM["drones"], "log": SWARM["log"],
                                              "ints": SWARM["ints"], "started": SWARM["started"]}}


def ctl_msgs(action: str) -> list:
    if not swarm_running():
        raise RuntimeError("No mission is running.")
    return [["/swarm/gcs/ctl", action]]


def cutoff_msgs(names: list) -> list:
    kill = [[f"/{n}/elq/cmd", "kill"] for n in names]
    disarm = [[f"/{n}/elq/cmd", "disarm"] for n in names]
    return kill * 3 + disarm * 3


STALE = ("elq_swarm.py", "elq_swarm_gcs.py", "hover_watch")


def _pids(pattern: str) -> list:
    out = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            argv = open(f"/proc/{pid}/cmdline", "rb").read().decode(errors="replace").split("\0")
        except OSError:
            continue
        if not argv or "python" not in os.path.basename(argv[0]):
            continue
        for a in argv[1:3]:
            if a.endswith(".py") and not a.startswith("/"):
                try:
                    a = os.path.join(os.readlink(f"/proc/{pid}/cwd"), a)
                except OSError:
                    pass
            if a.endswith(pattern):
                out.append(int(pid))
                break
    return out


async def estop_cleanup(delay: float = 1.5) -> list:
    await asyncio.sleep(delay)
    done = []
    p = SWARM["proc"]
    if p is not None and p.running:
        try:
            os.killpg(p.p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        done.append("elq_swarm_gcs ( GCS mission )")
    for pat in STALE:
        for pid in _pids(pat):
            try:
                os.kill(pid, signal.SIGKILL)
                done.append(f"{pat} pid {pid}")
            except ProcessLookupError:
                pass
    stops = [q.stop(grace=6.0) for q in LINKS.values() if q.running]
    done += [f"link {n}" for n, q in LINKS.items() if q.running]
    for pid, _ in _link_pids():
        try:
            os.kill(pid, signal.SIGINT)
            done.append(f"elq_link pid {pid}")
        except ProcessLookupError:
            pass
    await asyncio.gather(*stops)
    SWARM["ints"] = 2
    return done


def timer() -> dict | None:
    p = SWARM.get("proc")
    if p is None or not getattr(p, "tail", None):
        return None
    for line in reversed(list(p.tail)):
        if "GCS_TIMER" in line:
            try:
                SWARM["timer"] = tuple(map(float, line.split("GCS_TIMER", 1)[1].split()[:2]))
            except ValueError:
                pass
            break
    t = SWARM.get("timer")
    return {"start": t[0], "end": t[1], "done": not p.running} if t else None
