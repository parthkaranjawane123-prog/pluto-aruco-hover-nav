#!/usr/bin/env python3
"""Compare the phone tracker with the Python reference tracker on identical frames."""
import argparse
import gzip
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SM = HERE.parent.parent / "shape_markers"
sys.path.insert(0, str(SM))
sys.path.insert(0, str(HERE))
import shape_tracker as st
import calib_to_json

PKG = "com.corona.shapecam"
PHONE_DIR = f"/sdcard/Android/data/{PKG}/files/replay"
PHONE_OUT = f"/sdcard/Android/data/{PKG}/files/replay_out"


def d455_frames():
    cap = cv2.VideoCapture(str(SM / "arena_logs" / "20261118_d455" / "frames.mp4"))
    while True:
        ok, f = cap.read()
        if not ok:
            return
        yield cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)


def sim_frames():
    import sim_bench as sb
    size, dist, fps = (1920, 1080), 3.0, 30.0
    loc = st.Locator(size, cam_height=dist + 0.5)
    scene = sb.Scene(loc, dist, size, n=4, speed=0.0, seed=5)
    hw = dist * (size[0] / 2) / loc.f
    d1 = scene.drones[1]
    x_start, x_out, v = float(d1["c"][0]), hw + 0.15, 1.0
    t_go = 1.5
    t_out = t_go + (x_out - x_start) / v
    t_back = t_out + 2.0
    t_home = t_back + (x_out - x_start) / v
    base = scene.pose

    def pose(d, t):
        p, yaw = base(d, t)
        if d is d1 and t > t_go:
            x = x_start + v * (t - t_go) if t < t_out else x_out if t < t_back else max(x_start, x_out - v * (t - t_back))
            p = np.array([x, p[1], p[2]])
        return p, yaw

    scene.pose = pose
    rng = np.random.default_rng(0)
    for k in range(int((t_home + 2.0) * fps)):
        yield scene.frame(k, rng)[0]


def make_clip(work, name, frames, meta, calib=None, floor=None):
    d = work / name
    d.mkdir(parents=True, exist_ok=True)
    n = 0
    with gzip.open(d / "frames.gz", "wb", compresslevel=1) as fh:
        for g in frames:
            h, w = g.shape
            fh.write(np.ascontiguousarray(g).tobytes())
            n += 1
    meta.update(w=w, h=h, n=n)
    if calib:
        with open(d / "calib.json", "w") as fh:
            json.dump(calib_to_json.convert(calib, floor), fh)
        meta["calib"] = True
    (d / "meta.json").write_text(json.dumps(meta, indent=1))
    print(f"{name}: {n} frames {w}x{h}, {(d / 'frames.gz').stat().st_size / 1e6:.0f} MB")
    return d


def read_frames(d, meta):
    sz = meta["w"] * meta["h"]
    with gzip.open(d / "frames.gz", "rb") as fh:
        for _ in range(meta["n"]):
            b = fh.read(sz)
            yield np.frombuffer(b, np.uint8).reshape(meta["h"], meta["w"])


def run_python(d, calib=None, floor=None):
    meta = json.loads((d / "meta.json").read_text())
    W, H = meta["w"], meta["h"]
    for run in meta["runs"]:
        loc = st.Locator((W, H), calib, floor, meta["hfov"], meta["cam_height"])
        s = st.Settings(marker_mm=meta["marker_mm"], min_dist_m=meta["min_dist"], max_dist_m=meta["max_dist"],
                        fps=meta["fps"], fleet=tuple(run["fleet"]),
                        yaw_fix=True, yaw_vote=True)
        tr = st.ShapeTracker((W, H), loc.f, s)
        r_m = meta["marker_mm"] / 2000.0
        if meta.get("gate"):
            tr.plausible = st.height_gate(loc, r_m)
        with open(d / f"py_{run['name']}.jsonl", "w") as out:
            for k, g in enumerate(read_frames(d, meta)):
                t0 = time.perf_counter()
                tracks = tr.step(g)
                ents = st.marker_entries(tr, loc, tracks, r_m)
                ms = (time.perf_counter() - t0) * 1e3
                out.write(json.dumps({"frame": k + 1, "ms": round(ms, 3), "px_track": tr.px["track"],
                                      "px_search": tr.px["search"], "markers": ents}) + "\n")
        print(f"  python {d.name}/{run['name']} done")


def cmd_make(a):
    work = Path(a.work)
    calib_ok = a.calib and a.floor
    d = make_clip(work, "d455", d455_frames(),
                  dict(fps=30.0, marker_mm=76.0, hfov=87.0, cam_height=2.85, min_dist=0.5, max_dist=4.5,
                       gate=bool(calib_ok),
                       runs=[dict(name="nofleet", fleet=[]), dict(name="fleet", fleet=[1, 3, 4, 5, 6, 7, 8, 9])]),
                  a.calib if calib_ok else None, a.floor if calib_ok else None)
    run_python(d, a.calib if calib_ok else None, a.floor if calib_ok else None)
    d = make_clip(work, "sim", sim_frames(),
                  dict(fps=30.0, marker_mm=76.0, hfov=70.0, cam_height=3.5, min_dist=0.5, max_dist=4.5, gate=False,
                       runs=[dict(name="nofleet", fleet=[]), dict(name="fleet", fleet=[0, 1, 2, 3])]))
    run_python(d)


def adb(*args, check=True):
    return subprocess.run(["adb", *args], check=check, capture_output=True, text=True).stdout


def cmd_phone(a):
    work = Path(a.work)
    adb("shell", "am", "start", "-W", "-n", f"{PKG}/.MainActivity")
    for name in a.clips:
        d = work / name
        meta = json.loads((d / "meta.json").read_text())
        adb("shell", "mkdir", "-p", f"{PHONE_DIR}/{name}")
        adb("shell", "rm", "-f", f"{PHONE_OUT}/{name}/done", f"{PHONE_OUT}/{name}/error")
        have = adb("shell", "ls", "-l", f"{PHONE_DIR}/{name}", check=False)
        for f in ["frames.gz", "meta.json"] + (["calib.json"] if meta.get("calib") else []):
            size = (d / f).stat().st_size
            if f == "frames.gz" and f" {size} " in have:
                print(f"{name}/{f} already on the phone")
                continue
            print(f"push {name}/{f}")
            adb("push", str(d / f), f"{PHONE_DIR}/{name}/{f}")
        adb("shell", "am", "start", "-S", "-n", f"{PKG}/.MainActivity", "--es", "replay", name)
        t0 = time.time()
        while True:
            ls = adb("shell", "ls", f"{PHONE_OUT}/{name}", check=False)
            if "done" in ls.split() or "error" in ls.split():
                break
            if time.time() - t0 > 1800:
                sys.exit("phone replay timed out")
            time.sleep(3)
        if "error" in ls.split():
            print(adb("shell", "cat", f"{PHONE_OUT}/{name}/error"))
            sys.exit(f"phone replay of {name} failed")
        for run in meta["runs"]:
            adb("pull", f"{PHONE_OUT}/{name}/kt_{run['name']}.jsonl", str(d / f"kt_{run['name']}.jsonl"))
        print(f"{name}: phone done in {time.time() - t0:.0f} s")


def load(p):
    return [json.loads(line) for line in open(p)]


def wrapd(a):
    return abs((a + 180.0) % 360.0 - 180.0)


def compare(py, kt):
    n = min(len(py), len(kt))
    same_set, dpx, dr, dxyz, dyaw, extra = 0, [], [], [], [], []
    for k in range(n):
        a = {(m["id"], m["tag"]): m for m in py[k]["markers"]}
        b = {(m["id"], m["tag"]): m for m in kt[k]["markers"]}
        if set(a) == set(b):
            same_set += 1
        else:
            extra.append((py[k]["frame"], sorted(a), sorted(b)))
        for key in set(a) & set(b):
            p, q = a[key], b[key]
            dpx.append(math.hypot(p["px"][0] - q["px"][0], p["px"][1] - q["px"][1]))
            dr.append(abs(p["r_px"] - q["r_px"]))
            dxyz.append(1000 * math.dist(p["xyz"], q["xyz"]))
            if "yaw" in p and "yaw" in q:
                dyaw.append(wrapd(math.degrees(p["yaw"] - q["yaw"])))
    ms_py = np.array([f["ms"] for f in py[:n]])
    ms_kt = np.array([f["ms"] for f in kt[:n]])
    pub_py = sum(len(f["markers"]) for f in py[:n])
    pub_kt = sum(len(f["markers"]) for f in kt[:n])

    def q(v, p):
        return float(np.percentile(v, p)) if len(v) else float("nan")
    return dict(frames=n, same_set=same_set, published_py=pub_py, published_kt=pub_kt, matched=len(dpx),
                px_max=max(dpx, default=0), px_p99=q(dpx, 99), r_max=max(dr, default=0), r_p99=q(dr, 99),
                xyz_mm_p99=q(dxyz, 99), xyz_mm_max=max(dxyz, default=0), yaw_deg_p99=q(dyaw, 99),
                yaw_deg_max=max(dyaw, default=0),
                ms_py_mean=float(ms_py.mean()), ms_kt_mean=float(ms_kt.mean()), ms_kt_p99=q(ms_kt, 99),
                ms_kt_max=float(ms_kt.max()), first_diffs=extra[:5])


def cmd_compare(a):
    work = Path(a.work)
    rows = []
    for name in a.clips:
        meta = json.loads((work / name / "meta.json").read_text())
        for run in meta["runs"]:
            py, kt = work / name / f"py_{run['name']}.jsonl", work / name / f"kt_{run['name']}.jsonl"
            if not kt.exists():
                print(f"{name}/{run['name']}: no phone output")
                continue
            r = compare(load(py), load(kt))
            r["clip"] = f"{name}/{run['name']}"
            rows.append(r)
            print(json.dumps(r, indent=1, default=str))
    (work / "parity.json").write_text(json.dumps(rows, indent=1, default=str))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=["make", "phone", "compare"])
    ap.add_argument("--work", default="/tmp/shapecam_parity")
    ap.add_argument("--calib", help="D455 camera_calib.npz (for the d455 clip)")
    ap.add_argument("--floor", help="D455 floor_pose.npz")
    ap.add_argument("--clips", nargs="+", default=["d455", "sim"])
    a = ap.parse_args()
    {"make": cmd_make, "phone": cmd_phone, "compare": cmd_compare}[a.cmd](a)


if __name__ == "__main__":
    main()
