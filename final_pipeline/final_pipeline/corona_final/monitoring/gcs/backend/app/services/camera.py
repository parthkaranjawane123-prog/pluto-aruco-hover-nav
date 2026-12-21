import asyncio
import json
import os
import subprocess
import time
from pathlib import Path

from ..config import config, BACKEND_DIR, LOGS_DIR
from . import fleet_cfg

STATE = {"started": None, "log": None}


def cfg() -> dict:
    return config.gcs.get("camera", {})


def running() -> bool:
    out = subprocess.run(["pgrep", "-af", cfg().get("process", "phone_camera_node.py")], capture_output=True, text=True).stdout
    return any("pgrep" not in ln for ln in out.splitlines())


def status() -> dict:
    try:
        relay = json.loads((LOGS_DIR / 'camera' / 'relay_status.json').read_text())
        relay['fresh'] = time.time() - relay.get('updated', 0) < 3
        relay['receiving'] = relay['fresh'] and time.time() - (relay.get('last_packet') or 0) < 2
    except (OSError, ValueError):
        relay = {}
    return {"running": running(), "script": cfg().get("script"), "started": STATE["started"], "log": STATE["log"], "relay": relay}


def follows_fleet() -> bool:
    p = Path(os.path.expanduser(cfg().get("script") or ""))
    if not p.is_absolute():
        p = (BACKEND_DIR / p).resolve()
    return p.is_file() and "GCS_TAG_IDS" in p.read_text(errors="replace")


async def start(restart: bool = False) -> dict:
    if not cfg().get("script"):
        raise RuntimeError("No camera script configured ( fleet.yaml gcs.camera.script ).")
    if running() and not restart:
        return status()
    script = Path(os.path.expanduser(cfg()["script"]))
    if not script.is_absolute():
        script = (BACKEND_DIR / script).resolve()
    if not script.is_file():
        raise RuntimeError(f"Camera script not found: {script}")
    tags = fleet_cfg.tag_env()
    if not tags["GCS_TAG_IDS"]:
        raise RuntimeError("No drone in the fleet has a tag: assign one in Drones -> Manage fleet first.")
    logd = LOGS_DIR / "camera"; logd.mkdir(parents=True, exist_ok=True)
    log = logd / time.strftime("start_%Y%m%d_%H%M%S.txt")
    env = dict(os.environ, DISPLAY=os.environ.get("DISPLAY", ":1"))
    env.update(tags)
    env.pop("PYTHONPATH", None) if cfg().get("clean_pythonpath") else None
    with open(log, "w") as f:
        proc = subprocess.Popen(["bash", str(script)], cwd=str(script.parent), stdout=f, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, env=env, start_new_session=True)
    STATE.update(started=time.time(), log=str(log))
    for _ in range(40):
        await asyncio.sleep(1)
        txt = log.read_text(errors="replace")
        if "camera pipeline + RViz running" in txt:
            return status()
        if proc.poll() not in (None, 0):
            raise RuntimeError("Camera startup failed: " + txt.strip()[-400:])
        if "NOT PUBLISHING" in txt:
            raise RuntimeError("The phone camera is not publishing: is the phone connected ( adb ) and the camera app open? "
                               + txt.strip().splitlines()[-1][:200])
    return status()
