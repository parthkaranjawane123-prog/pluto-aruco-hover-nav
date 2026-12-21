import ipaddress
import os
import re

import yaml

from ..config import CONFIG_DIR, SIM_COLORS, config

MAX_DRONES = 20
MAX_TAG = 586


def public() -> list:
    return [{k: d.get(k) for k in ("id", "name", "ip", "tag_id", "color")} for d in config.drones]


def build(rows: list) -> tuple[list, dict]:
    old = {d["id"]: d for d in config.drones}
    if not 1 <= len(rows) <= MAX_DRONES:
        return [], {"fleet": f"A fleet has 1 to {MAX_DRONES} drones."}
    errors, out = {}, []
    ips, tags, seen_rows = set(), set(), set()
    for i, r in enumerate(rows):
        rid = r.get("id")
        if rid is not None and (rid not in old or rid in seen_rows):
            errors[str(i)] = f"Drone {rid} is not in the fleet ( reload the list )."
            continue
        if rid is not None:
            seen_rows.add(rid)
        try:
            ip = str(ipaddress.IPv4Address((r.get("ip") or "").strip()))
        except ValueError:
            errors[str(i)] = "Enter an IP address such as 192.168.0.60."
            continue
        tag = r.get("tag_id")
        if ip in ips:
            errors[str(i)] = f"{ip} is used twice."
        elif tag is not None and not 0 <= tag <= MAX_TAG:
            errors[str(i)] = f"Tags are 0 to {MAX_TAG}."
        elif tag is not None and tag in tags:
            errors[str(i)] = f"Tag {tag} is used twice."
        ips.add(ip)
        if tag is not None:
            tags.add(tag)
        out.append((rid, ip, tag))
    if errors:
        return [], errors
    drones, taken_ids = [], set()
    for rid, ip, tag in out:
        if tag is not None:
            did = tag
        else:
            did = next(k for k in range(1000, 2000) if k not in taken_ids and k not in tags)
        taken_ids.add(did)
        prev = old.get(rid) or old.get(did) or {}
        taken = {d.get("color") for d in drones}
        color = prev.get("color") if prev.get("color") and prev.get("color") not in taken else \
            next((c for c in SIM_COLORS if c not in taken), SIM_COLORS[did % len(SIM_COLORS)])
        drones.append({"id": did, "name": f"drone{did}", "control_state_topic": f"/drone{did}/drone/control_state",
                       "pose_topic": f"/drone{did}/whycon/poses", "tag_id": tag, "pose_index": 0, "color": color,
                       "ip": ip})
    return drones, {}


def _save_ip(d: dict):
    f = config.link_config_dir() / f"config_{d['name']}.yaml"
    c = (yaml.safe_load(f.read_text()) or {}) if f.is_file() else {}
    if (c.get("drone") or {}).get("ip") == d["ip"]:
        return
    c["drone"] = {**(c.get("drone") or {}), "name": d["name"], "ip": d["ip"]}
    c["drone"].setdefault("port", 23)
    c["elq"] = {"drone_id": d["id"], **(c.get("elq") or {})}
    f.parent.mkdir(parents=True, exist_ok=True)
    tmp = f.with_suffix(".yaml.tmp")
    tmp.write_text(yaml.safe_dump(c, sort_keys=False), encoding="utf-8")
    os.replace(tmp, f)


def save(drones: list):
    for d in drones:
        _save_ip(d)
    full = drones
    drones = [{k: v for k, v in d.items() if k != "ip"} for d in drones]
    path = CONFIG_DIR / "fleet.yaml"
    lines = path.read_text(encoding="utf-8").splitlines()
    a = next(i for i, ln in enumerate(lines) if re.match(r"drones:\s*(#.*)?$", ln))
    b = a + 1
    while b < len(lines) and (not lines[b].strip() or lines[b][0] in " -"):
        b += 1
    block = ["drones:"]
    for d in drones:
        item = yaml.safe_dump(d, sort_keys=False, allow_unicode=True).splitlines()
        block += ["  - " + item[0]] + ["    " + x for x in item[1:]]
    text = "\n".join(lines[:a] + block + [""] + lines[b:]) + "\n"
    want = {**yaml.safe_load("\n".join(lines)), "drones": drones}
    if yaml.safe_load(text) != want:
        raise RuntimeError("fleet.yaml could not be rewritten safely: edit it by hand.")
    tmp = path.with_suffix(".yaml.tmp")
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    os.replace(tmp, path)
    config.fleet["drones"] = full


def tag_env() -> dict:
    t = [d for d in config.drones if d.get("tag_id") is not None]
    return {"GCS_TAG_IDS": ",".join(str(d["tag_id"]) for d in t), "GCS_TAG_NAMES": ",".join(d["name"] for d in t)}
