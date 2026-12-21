import asyncio
import re
import shutil

from ..config import config

_TIME = re.compile(r"time[=<]([\d.]+)")


async def _ping(ip: str):
    proc = await asyncio.create_subprocess_exec(
        "ping", "-c", "1", "-W", "1", ip,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
    out, _ = await proc.communicate()
    m = _TIME.search(out.decode(errors="ignore"))
    return (float(m.group(1)) if m else None)


async def run(state):
    cfg = config.gcs.get("ping", {})
    if not cfg.get("enabled", True):
        return
    if not shutil.which("ping"):
        print("[pinger] `ping` not found - latency/loss disabled")
        return
    interval = float(cfg.get("interval_s", 2.0))
    while True:
        drones = list(state.drones.values())
        drones = [d for d in drones if d.cfg.get("ip")]
        results = await asyncio.gather(*[_ping(d.cfg["ip"]) for d in drones])
        for d, ms in zip(drones, results):
            if state.drones.get(d.id) is not d:
                continue
            state.ingest({"type": "link", "drone": d.id, "ok": ms is not None,
                          "latency_ms": None if ms is None else round(ms, 1)})
        await asyncio.sleep(interval)
