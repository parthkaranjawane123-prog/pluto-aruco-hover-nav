#!/usr/bin/env python3
"""Replay a recorded session through the shape tracker and score it against labelled ground truth."""
import argparse
import collections
import csv
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import shape_tracker as st


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    here = Path(__file__).parent
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--session", default=str(here / "arena_logs" / "20261118_d455"))
    ap.add_argument("--calib", help="camera_calib.npz of the session (else pinhole from --hfov)")
    ap.add_argument("--floor", help="floor_pose.npz of the session (enables the world-height gate)")
    ap.add_argument("--hfov", type=float, default=87.0)
    ap.add_argument("--cam-height", type=float, default=2.85)
    ap.add_argument("--min-dist", type=float, default=0.5)
    a = ap.parse_args()
    ses = Path(a.session)
    cfg = json.loads((ses / "eval.json").read_text())
    gt = collections.defaultdict(dict)
    with open(ses / "ground_truth.csv") as f:
        for r in csv.DictReader(f):
            gt[int(r["frame"])][int(r["tag"])] = (float(r["u_px"]), float(r["v_px"]), float(r["r_px"]))

    cap = cv2.VideoCapture(str(ses / "frames.mp4"))
    W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    loc = st.Locator((W, H), a.calib, a.floor, a.hfov, a.cam_height)
    r_m = cfg["marker_mm"] / 2000.0
    tr = st.ShapeTracker((W, H), loc.f, st.Settings(marker_mm=cfg["marker_mm"], min_dist_m=a.min_dist))
    if a.floor:
        tr.plausible = st.height_gate(loc, r_m)
    pub, ms, px = {}, [], []
    k = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        t0 = time.perf_counter()
        tracks = tr.step(g)
        ents = st.marker_entries(tr, loc, tracks, r_m)
        ms.append((time.perf_counter() - t0) * 1e3)
        px.append(tr.px["track"] + tr.px["search"])
        pub[k] = [dict(e, src=t.det.dot_src) for t, e in zip(tracks, ents) if e["tag_conf"] >= 0.8]
        k += 1

    n_gt = sum(len(v) for v in gt.values())
    per_n = collections.Counter(i for g in gt.values() for i in g)
    ok_n, wrong, fp = collections.Counter(), 0, 0
    seen = collections.defaultdict(set)
    for k, es in pub.items():
        g = gt.get(k, {})
        for e in es:
            near = [(math.hypot(e["px"][0] - u, e["px"][1] - v), i) for i, (u, v, r) in g.items()
                    if math.hypot(e["px"][0] - u, e["px"][1] - v) < max(r, 5.0)]
            if not near:
                fp += 1
            elif min(near)[1] == e["tag"]:
                ok_n[e["tag"]] += 1
                seen[k].add(e["tag"])
            else:
                wrong += 1
    print(f"edge blur learned from polygons: sigma {math.sqrt(tr.blur2):.2f} px ({tr.blur_n} readings)")
    print(f"{len(pub)} frames, {np.mean(ms):.1f} ms/frame (p95 {np.percentile(ms, 95):.1f}), "
          f"{np.mean(px) / 1e3:.0f} kpx thresholded per frame (Python, this machine)")
    print(f"found {sum(ok_n.values()) / n_gt:.1%} of {n_gt} labelled marker-frames   wrong ID {wrong}   not ours {fp}")
    print("  per ID " + "  ".join(f"{i}:{ok_n[i] / per_n[i]:.0%}" for i in sorted(per_n)))

    delays, n_app = [], 0
    for i in per_n:
        prev = -100
        for k in sorted(k for k in gt if i in gt[k]):
            if k - prev > 15:
                n_app += 1
                d = next((j - k for j in range(k, k + 90) if i in seen.get(j, ())), None)
                if d is not None:
                    delays.append(d)
            prev = k
    print(f"trust: {len(delays)} of {n_app} appearances trusted within 3 s; frames to trust median "
          f"{np.median(delays):.0f}, p90 {np.percentile(delays, 90):.0f}")

    err = collections.defaultdict(list)
    for k, es in pub.items():
        for sheet in cfg["sheets"]:
            on = [e for e in es if e["tag"] in sheet and "yaw" in e and e["yaw_conf"] >= 0.5]
            for e in on:
                ref = [r for r in on if r is not e and r["src"] == "blob"]
                if ref:
                    d = abs(math.degrees(wrap(e["yaw"] - ref[0]["yaw"])))
                    err[e["src"]].append(d / math.sqrt(2) if e["src"] == "blob" else d)
    for s, v in sorted(err.items()):
        v = np.array(v)
        print(f"yaw {s:>5}: {len(v)} readings vs a dot-blob marker on the same sheet: median {np.median(v):.2f}, "
              f"p90 {np.percentile(v, 90):.2f}, p99 {np.percentile(v, 99):.1f} deg, > 10 deg {np.mean(v > 10):.1%}")
    stat = cfg.get("static")
    if stat and a.floor:
        for i in stat["tags"]:
            es = [e for k, es in pub.items() if k >= stat["from_frame"] for e in es if e["tag"] == i]
            if len(es) < 3:
                continue
            X = np.array([e["xyz"] for e in es])
            F = []
            for e in es:
                rw = loc.R_wc.T @ loc.rays([e["px"]])[0]
                F.append(loc.cam_pos + (stat["z_m"] - loc.cam_pos[2]) / rw[2] * rw)
            F = np.array(F)
            tt = [t for t in tr.tracks if t.tag == i]
            if tt:
                print(f"   ID {i} own blur sigma {math.sqrt(tt[0].blur2):.2f} px from {tt[0].blur_n} readings")
            print(f"xyz static ID {i} ({len(es)} frames, R {np.median([e['r_px'] for e in es]):.1f} px): z from size "
                  f"{(X[:, 2].mean() - stat['z_m']) * 100:+.1f} cm bias, sd {X[:, 2].std() * 100:.2f} cm; x,y sd "
                  f"{X[:, 0].std() * 1000:.1f} / {X[:, 1].std() * 1000:.1f} mm; ray at known z: x,y sd "
                  f"{F[:, 0].std() * 1000:.1f} / {F[:, 1].std() * 1000:.1f} mm")
    if cfg.get("sheet_pairs_mm") and a.floor:
        ratio = []
        for k, es in pub.items():
            by = {e["tag"]: e for e in es}
            for ta, tb, mm in cfg["sheet_pairs_mm"]:
                if ta in by and tb in by:
                    zm = 0.5 * (by[ta]["xyz"][2] + by[tb]["xyz"][2])
                    pts = []
                    for e in (by[ta], by[tb]):
                        rw = loc.R_wc.T @ loc.rays([e["px"]])[0]
                        pts.append(loc.cam_pos + (zm - loc.cam_pos[2]) / rw[2] * rw)
                    ratio.append(np.linalg.norm(pts[0] - pts[1]) * 1000 / mm)
        if ratio:
            r = np.array(ratio)
            print(f"xyz sheet spacing (hand-held, tilted): {len(r)} pairs, measured / printed median {np.median(r):.3f}, "
                  f"p10 {np.percentile(r, 10):.3f}, p90 {np.percentile(r, 90):.3f}")
    if stat:
        for i in stat["tags"]:
            ys = np.array([e["yaw"] for k, es in pub.items() if k >= stat["from_frame"] for e in es
                           if e["tag"] == i and "yaw" in e and e["yaw_conf"] >= 0.5])
            if len(ys) > 2:
                m = math.atan2(np.sin(ys).mean(), np.cos(ys).mean())
                dev = np.degrees(np.abs(wrap(ys - m)))
                print(f"static ID {i}: {len(ys)} frames, yaw sd {np.sqrt(np.mean(dev ** 2)):.2f} deg, max {dev.max():.1f}")


if __name__ == "__main__":
    main()
