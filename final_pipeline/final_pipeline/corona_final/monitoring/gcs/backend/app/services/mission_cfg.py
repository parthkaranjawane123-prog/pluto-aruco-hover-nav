import math

import yaml

from ..config import CONFIG_DIR, config

PATH = CONFIG_DIR / "mission.yaml"
MIN_SPACING = 0.15
EDGE = 0.2
FLOOR = 0.25
CEIL_MARGIN = 0.05
VZ_MAX = 0.20

FIELDS = {
    "spacing_m": (MIN_SPACING, 5.0),
    "radius_m": (0.1, 5.0),
    "height_m": (0.3, 3.0),
    "amplitude_m": (0.0, 1.5),
    "period_s": (2.0, 30.0),
    "speed_mps": (0.05, 1.0),
}
BUILTIN = {"kind": "line", "drones": None, "spacing_m": 0.4, "radius_m": 0.5, "height_m": 1.0,
           "amplitude_m": 0.15, "period_s": 6.0, "speed_mps": 0.3, "sep_guard": False}


def closed_circle(m):
    out = dict(m)
    if out["kind"] == "circle":
        lap = 2 * math.pi * out["radius_m"] / out["speed_mps"]
        crests = max(1, math.floor(lap / out["period_s"] + 0.5))
        out["period_s"] = lap / crests
    return out


def load_default(total: int | None = None) -> dict:
    try:
        with open(PATH, encoding="utf-8") as f:
            d = yaml.safe_load(f) or {}
    except FileNotFoundError:
        d = {}
    out = dict(BUILTIN)
    out.update({k: d[k] for k in BUILTIN if k in d})
    total = total or len(config.drones)
    out["drones"] = min(total, max(1, int(out["drones"] or total)))
    return out


def geometry() -> dict:
    a = config.camera["arena"]
    return {
        "width_m": round((a["x_max"] - a["x_min"]) - 2 * EDGE, 3),
        "half_m": round(min(a["x_max"] - a["x_min"], a["y_max"] - a["y_min"]) / 2 - EDGE, 3),
        "zmax_m": round(a.get("z_max", 2.0) - CEIL_MARGIN, 3),
        "floor_m": FLOOR,
        "min_spacing_m": MIN_SPACING,
        "vz_max_mps": VZ_MAX,
        "period_s": list(FIELDS["period_s"]),
        "speed_mps": list(FIELDS["speed_mps"]),
    }


def limits(n: int) -> dict:
    a = config.camera["arena"]
    width = (a["x_max"] - a["x_min"]) - 2 * EDGE
    half = min(a["x_max"] - a["x_min"], a["y_max"] - a["y_min"]) / 2 - EDGE
    zmax = a.get("z_max", 2.0) - CEIL_MARGIN
    r_min = MIN_SPACING / (2 * math.sin(math.pi / n)) if n > 1 else 0.1
    return {
        "drones": n,
        "spacing_m": [MIN_SPACING, round(width / (n - 1), 2) if n > 1 else 5.0],
        "radius_m": [round(max(0.1, r_min), 2), round(half, 2)],
        "height_m": [FLOOR + 0.05, round(zmax, 2)],
        "amplitude_m": [0.0, round(max(0.0, (zmax - FLOOR) / 2), 2)],
        "period_s": list(FIELDS["period_s"]),
        "speed_mps": list(FIELDS["speed_mps"]),
        "min_spacing_m": MIN_SPACING,
    }


def validate(raw: dict, n: int):
    errors = {}
    cfg = {}
    total = n
    try:
        n = int(raw.get("drones") or total)
    except (TypeError, ValueError):
        n = 0
    if not 1 <= n <= total:
        errors["drones"] = f"Choose 1 to {total} drones."
        n = max(1, min(total, n))
    cfg["drones"] = n
    kind = raw.get("kind")
    if kind not in ("line", "circle"):
        errors["kind"] = "Choose line or circle."
        kind = "line"
    cfg["kind"] = kind
    cfg["sep_guard"] = raw.get("sep_guard") is True
    for k, (lo, hi) in FIELDS.items():
        try:
            v = float(raw.get(k, BUILTIN[k]))
            if not math.isfinite(v):
                raise ValueError
        except (TypeError, ValueError):
            errors[k] = "Enter a number."
            continue
        if not lo <= v <= hi:
            errors[k] = f"Must be between {lo:g} and {hi:g}."
        cfg[k] = round(v, 3)
    if errors:
        return cfg, errors

    lim = limits(n)
    if cfg["spacing_m"] < MIN_SPACING:
        errors["spacing_m"] = f"Spacing must be at least {MIN_SPACING * 100:.0f} cm."
    if kind == "line" and n > 1 and cfg["spacing_m"] > lim["spacing_m"][1]:
        errors["spacing_m"] = f"{n} drones at this spacing do not fit the arena: use at most {lim['spacing_m'][1]:.2f} m."
    if kind == "circle":
        chord = 2 * cfg["radius_m"] * math.sin(math.pi / n) if n > 1 else 1.0
        if chord < MIN_SPACING:
            errors["radius_m"] = (f"At this radius neighbours are {chord * 100:.0f} cm apart; the minimum is "
                                  f"{MIN_SPACING * 100:.0f} cm. Use at least {lim['radius_m'][0]:.2f} m.")
        elif cfg["radius_m"] > lim["radius_m"][1]:
            errors["radius_m"] = f"The circle does not fit the arena: use at most {lim['radius_m'][1]:.2f} m."
    zmax = lim["height_m"][1]
    if not (lim["height_m"][0] <= cfg["height_m"] <= zmax):
        errors["height_m"] = f"Height must be between {lim['height_m'][0]:.2f} and {zmax:.2f} m."
    elif cfg["height_m"] - cfg["amplitude_m"] < FLOOR:
        errors["amplitude_m"] = f"The wave would come within {FLOOR * 100:.0f} cm of the floor: lower the amplitude or raise the height."
    elif cfg["height_m"] + cfg["amplitude_m"] > zmax:
        errors["amplitude_m"] = f"The wave would go above {zmax:.2f} m: lower the amplitude or the height."
    for k in ("period_s", "speed_mps"):
        lo, hi = FIELDS[k]
        if not (lo <= cfg[k] <= hi):
            errors[k] = f"Must be between {lo:g} and {hi:g}."
    if kind == "line" and "period_s" not in errors and "amplitude_m" not in errors:
        vz = cfg["amplitude_m"] * 2 * math.pi / cfg["period_s"]
        if vz > VZ_MAX:
            errors["period_s"] = (f"The wave would climb and sink at {vz:.2f} m/s, the drones manage {VZ_MAX:.2f}: "
                                  f"use a period of at least {math.ceil(cfg['amplitude_m'] * 2 * math.pi / VZ_MAX * 10) / 10:.1f} s "
                                  f"or a smaller amplitude.")
    return cfg, errors


def save_default(cfg: dict):
    head = ("# mission.yaml - mission defaults ( written by \"Set as default\" in the GCS )\n"
            "# kind: line | circle. Distances in metres, speed in m/s, period in seconds.\n")
    with open(PATH, "w", encoding="utf-8") as f:
        f.write(head)
        yaml.safe_dump({k: cfg[k] for k in BUILTIN if k in cfg}, f, sort_keys=False)
