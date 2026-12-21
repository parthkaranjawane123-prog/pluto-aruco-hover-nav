import csv
import math
import os
import re
import time
from pathlib import Path

from ..config import config, LOGS_DIR

PAT = re.compile(r"^(\d{8}_\d{6})_(drone\d+)_elq\.csv$")
FLYING = {"CLIMB", "HOLD", "RAMP", "MISSION", "STREAM", "LAND"}
TRACK = {"MISSION", "STREAM", "HOLD"}


def _roots():
    ws = Path(config.gcs.get("gazebo", {}).get("workspace") or Path(__file__).resolve().parents[5])
    home = LOGS_DIR
    return [(home / "flight_logs", "real"), (home / "gazebo", "gazebo"), (ws / "logs", None)]


def _kind(path: Path, default):
    s = str(path)
    if default:
        return default
    return "gazebo" if ("sim2real/conflict_guard" in s or "gazebo" in s) else "real"


def list_runs():
    runs = {}
    seen = set()
    for root, kind in _roots():
        if not root.is_dir():
            continue
        for f in root.rglob("*_elq.csv"):
            m = PAT.match(f.name)
            if not m or f.resolve() in seen:
                continue
            seen.add(f.resolve())
            key = f"{f.parent}|{m.group(1)}"
            r = runs.setdefault(key, {"id": key, "stamp": m.group(1), "dir": str(f.parent), "kind": _kind(f.parent, kind),
                                      "label": "Gazebo session, all missions" if f.parent.name == "sim2real" and kind == "gazebo" else f.parent.name,
                                      "drones": [], "size": 0, "flown": False})
            r["drones"].append(m.group(2))
            r["size"] += f.stat().st_size
    out = list_missions()
    for r in runs.values():
        r["drones"].sort(key=lambda d: int(d[5:]))
        r["flown"] = any(_flew(Path(r["dir"]) / f"{r['stamp']}_{d}_elq.csv") for d in r["drones"])
        out.append(r)
    out.sort(key=lambda r: r["stamp"], reverse=True)
    return out


FLY_RE = re.compile(r"^fly_(gazebo|gcs\w*)_(\d{8}_\d{6})\.txt$")


def _fly_info(f: Path):
    drones, form, win, sim = [], "", None, None
    with open(f, errors="replace") as fh:
        for line in fh:
            if line.startswith("# ") and not drones:
                a = line.split()
                for i, w in enumerate(a):
                    if w.endswith(".py") and i + 1 < len(a):
                        drones = [d for d in a[i + 1].split(",") if d.startswith("drone")]
                    if w == "--formation" and i + 1 < len(a):
                        form = a[i + 1]
            elif line.startswith(("GCS_TIMER ", "GCS_TIMER_SIM ")):
                v = line.split()
                if len(v) >= 3:
                    if v[0] == "GCS_TIMER_SIM":
                        sim = (float(v[1]), float(v[2]))
                    else:
                        win = (float(v[1]), float(v[2]))
    return drones, form, (win + sim if win and sim else win)


def list_missions():
    out = []
    for root, kind in _roots()[:2]:
        if not root.is_dir():
            continue
        for f in root.glob("fly_*.txt"):
            m = FLY_RE.match(f.name)
            if not m:
                continue
            try:
                drones, form, win = _fly_info(f)
            except OSError:
                continue
            if not drones or not win:
                continue
            out.append({"id": f"mission|{f}", "stamp": m.group(2), "dir": str(f.parent), "kind": kind,
                        "label": f"{form or 'mission'} · {len(drones)} drone{'s' if len(drones) > 1 else ''} (GCS)",
                        "drones": drones, "size": f.stat().st_size, "flown": True})
    return out


def _mission_files(f: Path, drones, t0):
    cands = [f.parent, f.parent / "sim2real", f.parent.parent / "flight_logs"]
    out = {}
    for d in drones:
        best = None
        for c in cands:
            for e in c.glob(f"*_{d}_elq.csv") if c.is_dir() else []:
                m = PAT.match(e.name)
                if not m:
                    continue
                st = time.mktime(time.strptime(m.group(1), "%Y%m%d_%H%M%S"))
                if st <= t0 + 1 and (best is None or st > best[0]):
                    best = (st, e)
        if best:
            out[d] = best[1]
    return out


def _flew(p: Path) -> bool:
    try:
        with open(p, errors="replace") as fh:
            return any(f",{s}," in fh.read() for s in TRACK)
    except OSError:
        return False


def _f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def _read(p: Path, win=None):
    rows = []
    with open(p, newline="", errors="replace") as fh:
        for r in csv.DictReader(fh):
            if r.get("state") not in FLYING:
                continue
            v = [_f(r.get(k)) for k in ("t", "x", "y", "h", "rx", "ry", "rh")]
            if None in v or (win and not (win[0] <= v[0] <= win[1])):
                continue
            rows.append((r["state"], *v))
    return rows


def _truth(dirp: Path, stamp: str, drone: str, win=None):
    p = dirp / f"{stamp}_{drone}_gt_10hz.csv"
    if not p.is_file():
        p = dirp / f"{stamp}_{drone}_gt.csv"
    if not p.is_file():
        return None
    out = []
    with open(p, newline="") as fh:
        for r in csv.DictReader(fh):
            v = [_f(r.get(k)) for k in ("t", "gt_x", "gt_y", "gt_h", "rx", "ry", "rh")]
            if None not in v and r.get("state") in TRACK and (not win or win[0] <= v[0] <= win[1]):
                out.append(v)
    return out


def _stats(e_xy, e_z):
    if not e_xy:
        return None
    n = len(e_xy)
    e3 = [math.hypot(a, b) for a, b in zip(e_xy, e_z)]
    rms = lambda a: math.sqrt(sum(x * x for x in a) / n)
    return {"n": n, "rms_xy_cm": rms(e_xy) * 100, "max_xy_cm": max(e_xy) * 100, "rms_z_cm": rms(e_z) * 100,
            "max_z_cm": max(abs(z) for z in e_z) * 100, "rms_3d_cm": rms(e3) * 100, "max_3d_cm": max(e3) * 100}


def report(run_id: str, max_pts: int = 600):
    win, files = None, None
    if run_id.startswith("mission|"):
        fly = Path(run_id[8:])
        dirp_s, stamp = str(fly.parent), FLY_RE.match(fly.name).group(2)
    else:
        dirp_s, stamp = run_id.rsplit("|", 1)
        fly = None
    dirp = Path(dirp_s)
    allowed = [r for r, _ in _roots()]
    if not any(dirp.resolve().is_relative_to(a.resolve()) for a in allowed if a.exists()):
        raise ValueError("run not in the log folders")
    if fly:
        names, _, w = _fly_info(fly)
        ws = w[2:] or w[:2]
        win = (ws[0] - 8.0, ws[1] + 20.0)
        files = _mission_files(fly, names, w[0])
    else:
        files = {PAT.match(f.name).group(2): f for f in sorted(dirp.glob(f"{stamp}_drone*_elq.csv"))}
    drones, t0, series, src = {}, None, {}, {}
    for d, f in files.items():
        src[d] = f
        rows = _read(f, win)
        if rows:
            series[d] = rows
            t0 = rows[0][1] if t0 is None else min(t0, rows[0][1])
    for d, rows in series.items():
        step = max(1, len(rows) // max_pts)
        e_xy, e_z = [], []
        for s, t, x, y, h, rx, ry, rh in rows:
            if s in TRACK:
                e_xy.append(math.hypot(x - rx, y - ry)); e_z.append(h - rh)
        pts = [[round(t - t0, 2), round(x, 3), round(y, 3), round(h, 3), round(rx, 3), round(ry, 3), round(rh, 3), s in TRACK]
               for s, t, x, y, h, rx, ry, rh in rows[::step]]
        fm = PAT.match(src[d].name)
        tr = _truth(src[d].parent, fm.group(1), d, win)
        truth = _stats([math.hypot(a[1] - a[4], a[2] - a[5]) for a in tr], [a[3] - a[6] for a in tr]) if tr else None
        drones[d] = {"points": pts, "estimate": _stats(e_xy, e_z), "truth": truth,
                     "duration_s": round(rows[-1][1] - rows[0][1], 1)}
    sep = None
    names = list(series)
    if len(names) > 1:
        import numpy as np
        T = np.arange(t0, max(series[d][-1][1] for d in names), 0.05)
        P = {}
        for d in names:
            a = np.array([r[1:5] for r in series[d]])
            P[d] = [np.interp(T, a[:, 0], a[:, k], left=np.nan, right=np.nan) for k in (1, 2, 3)]
        best = None
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                u, v = P[names[i]], P[names[j]]
                r = np.sqrt((u[0] - v[0]) ** 2 + (u[1] - v[1]) ** 2 + (u[2] - v[2]) ** 2)
                r[(u[2] < 0.3) | (v[2] < 0.3)] = np.nan
                if np.all(np.isnan(r)):
                    continue
                k = int(np.nanargmin(r))
                if best is None or r[k] < best[0]:
                    best = (float(r[k]), names[i], names[j], float(T[k] - t0))
        if best:
            sep = {"min_m": round(best[0], 3), "pair": [best[1], best[2]], "t": round(best[3], 1)}
    fly = fly or next((p for p in sorted(dirp.glob("fly*.txt"))), None)
    events = []
    if fly:
        for line in open(fly, errors="replace"):
            if any(k in line for k in ("SEP_GUARD", "COMM LOSS", "LANDS", "fault", "FAULT")):
                events.append(line.strip()[:200])
    return {"id": run_id, "stamp": stamp, "dir": dirp_s, "label": dirp.name, "drones": drones,
            "separation": sep, "events": events[:60]}


def delete_runs(ids):
    import shutil
    import uuid
    from ..config import DATA_DIR
    known = {r['id']: r for r in list_runs()}
    if not ids or any(i not in known for i in ids):
        raise ValueError("Selection contains an unknown run; refresh the list")
    files = set()
    for ident in ids:
        r = known[ident]
        if ident.startswith('mission|'):
            files.add(Path(ident[8:]))
        else:
            files.update(Path(r['dir']).glob(r['stamp'] + '_drone*.csv'))
    roots = [p.resolve() for p, _ in _roots()]
    for p in files:
        if p.is_symlink() or not any(p.resolve().is_relative_to(root) for root in roots):
            raise ValueError("Invalid run file")
    destination = DATA_DIR / 'deleted_runs' / uuid.uuid4().hex
    destination.mkdir(parents=True)
    for n, p in enumerate(sorted(files)):
        shutil.move(str(p), str(destination / (str(n) + '_' + p.name)))
    return {'deleted': len(ids)}
