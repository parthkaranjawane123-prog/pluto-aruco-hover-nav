#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import time

import cv2
import numpy as np

from shape_tracker import (CARD, DOT_DIST, DOT_R, INNER_SCALE, HOLE_SCALE, Locator, Settings, ShapeTracker,
                           height_gate, marker_entries, shape_outline, tag_parts)

S = 8
INK, PAPER = 28.0, 215.0
BODY, PROP = 42.0, 70.0


def marker_layers(tag, r_m, card=CARD):
    shape, inner = tag_parts(tag)
    x0, x1, y0, y1 = card
    L = []
    L.append((np.array([[-.035, -.035], [.035, -.035], [.035, .035], [-.035, .035]]), BODY, 1.0))
    for sx in (-1, 1):
        for sy in (-1, 1):
            a = np.array([sx, sy]) / math.sqrt(2)
            n = np.array([-a[1], a[0]]) * 0.006
            L.append((np.array([n, a * 0.09 + n, a * 0.09 - n, -n]), BODY, 1.0))
            t = np.linspace(0, 2 * np.pi, 40, endpoint=False)
            L.append((np.stack([np.cos(t), np.sin(t)], 1) * 0.033 + a * 0.09, PROP, 0.35))
    L.append((np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]) * r_m, PAPER, 1.0))
    L.append((shape_outline(shape) * r_m, INK, 1.0))
    L.append((shape_outline(shape, HOLE_SCALE) * r_m, PAPER, 1.0))
    if inner:
        L.append((shape_outline(shape, INNER_SCALE) * r_m, INK, 1.0))
    L.append((shape_outline("circle", DOT_R) * r_m + [0, DOT_DIST * r_m], INK, 1.0))
    return L


DECOY_INKS = ((30.0, 30.0, 200.0), (200.0, 40.0, 20.0))


def decoy_layers(tag, r_m, k):
    ink = DECOY_INKS[k % len(DECOY_INKS)]
    return [(p, ink if v == INK else v, a) for p, v, a in marker_layers(tag, r_m)]


def _chan(layers, ch):
    return [(p, v[ch] if isinstance(v, tuple) else v, a) for p, v, a in layers]


def whycon_layers():
    t = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    circ = np.stack([np.cos(t), np.sin(t)], 1)
    L = [(np.array([[-.035, -.035], [.035, -.035], [.035, .035], [-.035, .035]]), BODY, 1.0)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            a = np.array([sx, sy]) / math.sqrt(2)
            L.append((circ * 0.033 + a * 0.09, PROP, 0.35))
    L.append((np.array([[-.03, -.03], [.03, -.03], [.03, .03], [-.03, .03]]), PAPER, 1.0))
    L.append((circ * 0.0225, INK, 1.0))
    L.append((circ * 0.0095, PAPER, 1.0))
    return L


def add_clutter(floor, loc, rng, z=0.0):
    H, W = floor.shape
    S4 = 4
    big = cv2.resize(floor, None, fx=S4, fy=S4, interpolation=cv2.INTER_NEAREST)
    ppm = loc.f / (loc.cam_pos[2] - z) * S4

    def P(x, y):
        return (int(x * S4), int(y * S4))
    for _ in range(10):
        x, y = rng.uniform(0, W), rng.uniform(0, H)
        w, h, a = rng.uniform(0.2, 0.6) * ppm, rng.uniform(0.2, 0.5) * ppm, rng.uniform(0, 180)
        box = cv2.boxPoints(((x * S4, y * S4), (w, h), a)).astype(np.int32)
        cv2.fillPoly(big, [box + 3], 120.0)
        cv2.fillPoly(big, [box], 225.0)
    for _ in range(14):
        x0, y0 = rng.uniform(0, W), rng.uniform(0, H)
        L, a = rng.uniform(0.2, 1.2) * ppm / S4, rng.uniform(0, np.pi)
        cv2.line(big, P(x0, y0), P(x0 + L * math.cos(a), y0 + L * math.sin(a)), float(rng.uniform(40, 110)),
                 int(rng.uniform(0.02, 0.05) * ppm))
    for _ in range(6):
        pts = np.cumsum(rng.normal(0, 0.06 * ppm / S4, (30, 2)), axis=0) + [rng.uniform(0, W), rng.uniform(0, H)]
        cv2.polylines(big, [(pts * S4).astype(np.int32)], False, 25.0, max(2, int(0.008 * ppm)))
    for _ in range(4):
        x, y = rng.uniform(0, W), rng.uniform(0, H)
        cv2.circle(big, P(x, y), int(0.03 * ppm), 225.0, -1)
        cv2.circle(big, P(x, y), int(0.0225 * ppm), 25.0, -1)
        cv2.circle(big, P(x, y), int(0.0095 * ppm), 225.0, -1)
    x, y = rng.uniform(0.2, 0.8) * W, rng.uniform(0.2, 0.8) * H
    m = np.zeros(big.shape, np.uint8)
    cv2.ellipse(m, P(x, y), (int(0.25 * ppm), int(0.15 * ppm)), rng.uniform(0, 180), 0, 360, 1, -1)
    stripes = ((np.arange(big.shape[1])[None, :] + np.arange(big.shape[0])[:, None]) // int(0.03 * ppm)) % 2
    big[m > 0] = np.where(stripes[m > 0] > 0, 120.0, 45.0)
    floor[:] = cv2.resize(big, (W, H), interpolation=cv2.INTER_AREA)


def project(loc: Locator, P):
    p = (loc.R_wc @ P.T).T + loc.t_wc
    uv = (loc.K @ (p / p[:, 2:3]).T).T
    return uv[:, :2]


def to_world(poly, centre, yaw):
    front = np.array([math.cos(yaw), math.sin(yaw)])
    right = np.array([math.sin(yaw), -math.cos(yaw)])
    xy = centre[:2] + poly[:, :1] * right + poly[:, 1:2] * front
    return np.concatenate([xy, np.full((len(poly), 1), centre[2])], axis=1)


def render_marker(img, loc, layers, poses):
    uv_all = [project(loc, to_world(p, poses[0][0], poses[0][1])) for p, _, _ in layers]
    allp = np.concatenate(uv_all + [project(loc, to_world(layers[0][0], poses[-1][0], poses[-1][1]))])
    pad = 12
    x0, y0 = np.floor(allp.min(0)).astype(int) - pad
    x1, y1 = np.ceil(allp.max(0)).astype(int) + pad
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(img.shape[1], x1), min(img.shape[0], y1)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return
    bg = img[y0:y1, x0:x1]
    acc = np.zeros_like(bg)
    for centre, yaw in poses:
        big = cv2.resize(bg, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
        for poly, val, alpha in layers:
            uv = (project(loc, to_world(poly, centre, yaw)) - [x0, y0] + 0.5) * S - 0.5
            pts = np.round(uv * 16).astype(np.int32).reshape(-1, 1, 2)
            if alpha >= 1.0:
                cv2.fillPoly(big, [pts], float(val), cv2.LINE_8, shift=4)
            else:
                m = np.zeros(big.shape, np.uint8)
                cv2.fillPoly(m, [pts], 1, cv2.LINE_8, shift=4)
                big[m > 0] = (1 - alpha) * big[m > 0] + alpha * val
        acc += cv2.resize(big, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
    img[y0:y1, x0:x1] = acc / len(poses)


class Scene:
    def __init__(self, loc: Locator, dist, size, n=10, speed=0.8, seed=1, r_m=0.0385, fps=30.0, exposure=0.006,
                 card=CARD, clutter=False, foreign=0, floor_level=150.0, decoys=0, colour=False):
        self.loc, self.r_m, self.fps, self.exp = loc, r_m, fps, exposure
        W, H = size
        rng = np.random.default_rng(seed)
        self.z0 = loc.cam_pos[2] - dist
        hw = dist * (W / 2) / loc.f - 0.3
        hh = dist * (H / 2) / loc.f - 0.25
        cols, rows = 5, 2
        self.drones = []
        for i in range(n):
            cx = -hw + (2 * hw) * ((i % cols) + 0.5) / cols
            cy = -hh + (2 * hh) * ((i // cols) + 0.5) / rows
            v = speed * (i % 5) / 4
            rad = max(0.12, v * v / 6.0)
            room = 0.5 * min(2 * hw / cols, 2 * hh / rows) - 0.14
            rad = max(0.02, min(rad, room))
            self.drones.append(dict(tag=i, c=np.array([cx, cy]), rad=rad, w=v / rad * rng.choice([-1, 1]),
                                    ph=rng.uniform(0, 2 * np.pi), yaw0=rng.uniform(-np.pi, np.pi),
                                    yaw_rate=math.radians(rng.uniform(-40, 40)), zph=rng.uniform(0, 6.28),
                                    layers=marker_layers(i, r_m, card)))
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        light = 0.8 + 0.35 * (xx / W) - 0.15 * (yy / H)
        tex = cv2.GaussianBlur(rng.normal(0, 10, (H, W)).astype(np.float32), (0, 0), 3)
        self.floor = floor_level * light + tex
        if clutter:
            add_clutter(self.floor, loc, rng)
        self.light = light
        self.foreign = []
        for i in range(foreign):
            self.foreign.append(dict(tag=-1, c=np.array([rng.uniform(-hw, hw), rng.uniform(-hh, hh)]), rad=0.3,
                                     w=1.5, ph=rng.uniform(0, 6.28), yaw0=0.0, yaw_rate=0.5, zph=0.0,
                                     layers=whycon_layers()))
        for i in range(decoys):
            self.foreign.append(dict(tag=-1, c=np.array([rng.uniform(-hw, hw), rng.uniform(-hh, hh)]), rad=0.25,
                                     w=1.2, ph=rng.uniform(0, 6.28), yaw0=rng.uniform(-3, 3), yaw_rate=0.4,
                                     zph=0.0, layers=decoy_layers(i % 10, r_m, i)))
        self.colour = colour or decoys > 0
        self.last_bgr = None
        self.hidden = set()

    def pose(self, d, t):
        a = d["ph"] + d["w"] * t
        c = d["c"] + d["rad"] * np.array([math.cos(a), math.sin(a)])
        z = self.z0 + 0.05 * math.sin(d["zph"] + 0.7 * t)
        return np.array([c[0], c[1], z]), d["yaw0"] + d["yaw_rate"] * t

    def frame(self, k, rng, blur=0.8, noise=3.0, jpeg=None):
        t = k / self.fps
        truth = []
        for d in self.drones:
            if d["tag"] not in self.hidden:
                truth.append((d["tag"],) + self.pose(d, t))
        planes = []
        for ch in (range(3) if self.colour else [None]):
            img = self.floor.copy()
            for d in self.drones + self.foreign:
                if d["tag"] >= 0 and d["tag"] in self.hidden:
                    continue
                sub = [self.pose(d, t + self.exp * (j / 4 - 0.5)) for j in range(5)]
                render_marker(img, self.loc, d["layers"] if ch is None else _chan(d["layers"], ch), sub)
            img = img * np.clip(self.light / self.light.mean(), 0.7, 1.3)
            img = cv2.GaussianBlur(img, (0, 0), blur) + rng.normal(0, noise, img.shape)
            planes.append(np.clip(img, 0, 255).astype(np.uint8))
        if not self.colour:
            img = planes[0]
            if jpeg:
                img = cv2.imdecode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, jpeg])[1], cv2.IMREAD_GRAYSCALE)
            return img, truth
        bgr = np.dstack(planes)
        if jpeg:
            bgr = cv2.imdecode(cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, jpeg])[1], cv2.IMREAD_COLOR)
        self.last_bgr = bgr
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), truth


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def run(dist, size, frames=240, speed=0.8, hfov=70.0, seed=1, save=None, stripes=8, card=CARD, settings=None,
        noise=3.0, exposure=0.006, clutter=False, foreign=0, jpeg=None, blur=0.8, r_m=0.0385, floor_level=150.0,
        gate=True, decoys=0, use_colour=True):
    W, H = size
    loc = Locator(size, hfov_deg=hfov, cam_height=dist + 0.5)
    scene = Scene(loc, dist, size, speed=speed, seed=seed, card=card, exposure=exposure, clutter=clutter,
                  foreign=foreign, r_m=r_m, floor_level=floor_level, decoys=decoys)
    tr = ShapeTracker(size, loc.f, settings or Settings(stripes=stripes))
    if gate:
        tr.plausible = height_gate(loc, r_m)
    false_pub = false_trust = n_tracks = 0
    rng = np.random.default_rng(seed + 100)
    n_tot = found = id_ok = id_bad = 0
    lock = {}
    e_plane, e_size, e_z, e_yaw, ms, px = [], [], [], [], [], []
    yaw_n = 0
    warm = stripes + 6
    for k in range(frames):
        img, truth = scene.frame(k, rng, noise=noise, jpeg=jpeg, blur=blur)
        if save and k == 30:
            cv2.imwrite(save, img)
        t0 = time.perf_counter()
        tracks = tr.step(img, scene.last_bgr if use_colour else None)
        ents = marker_entries(tr, loc, tracks, r_m)
        ms.append((time.perf_counter() - t0) * 1e3)
        px.append(tr.px["track"] + tr.px["search"])
        if k >= warm:
            n_tracks += len(tr.tracks)
            uvs = [(t, project(loc, P[None])[0]) for t, P, _ in truth]
            r_px0 = loc.f * r_m / dist
            for e in ents:
                near = [t for t, uv in uvs if math.hypot(e["px"][0] - uv[0], e["px"][1] - uv[1]) < r_px0]
                if not near:
                    false_pub += 1
                    false_trust += e["tag_conf"] >= 0.8
                elif e["tag_conf"] >= 0.8 and e["tag"] != near[0]:
                    false_trust += 1
        for tag, P, yaw in truth:
            uv = project(loc, P[None])[0]
            r_px = loc.f * r_m / dist
            best = min(ents, key=lambda e: math.hypot(e["px"][0] - uv[0], e["px"][1] - uv[1]), default=None)
            hit = best is not None and math.hypot(best["px"][0] - uv[0], best["px"][1] - uv[1]) < r_px
            if hit and best["tag"] == tag and best["tag_conf"] >= 0.8 and tag not in lock:
                lock[tag] = k
            if k < warm:
                continue
            n_tot += 1
            if not hit:
                continue
            found += 1
            if best["tag_conf"] >= 0.8:
                id_ok += best["tag"] == tag
                id_bad += best["tag"] != tag
            ray = np.array(best["ray"])
            s = (P[2] - loc.cam_pos[2]) / ray[2]
            p_plane = loc.cam_pos + s * ray
            e_plane.append(math.hypot(*(p_plane[:2] - P[:2])))
            e_size.append(math.hypot(best["xyz"][0] - P[0], best["xyz"][1] - P[1]))
            e_z.append(best["xyz"][2] - P[2])
            if "yaw" in best:
                yaw_n += 1
                e_yaw.append(abs(wrap(best["yaw"] - yaw)))
    ms = np.array(ms[warm:])
    e_z = np.array(e_z) * 100

    def pct(a, q):
        return np.percentile(a, q) if len(a) else float("nan")
    res = dict(dist=dist, size=f"{W}x{H}", r_px=loc.f * r_m / dist, found=found / n_tot, id_ok=id_ok / n_tot,
               id_bad=id_bad / n_tot, lock_max=max(lock.values()) if len(lock) == 10 else None,
               locked=len(lock), xy_plane=pct(e_plane, 50) * 100, xy_plane95=pct(e_plane, 95) * 100,
               xy_size=pct(e_size, 50) * 100, z_bias=pct(e_z, 50), z_sd=np.std(e_z) if len(e_z) else float("nan"),
               yaw_rate=yaw_n / max(found, 1), yaw_med=math.degrees(np.median(e_yaw)) if e_yaw else float("nan"),
               yaw95=math.degrees(np.percentile(e_yaw, 95)) if e_yaw else float("nan"),
               ms=ms.mean(), ms95=np.percentile(ms, 95), ms_max=ms.max(), kpx=np.mean(px[warm:]) / 1e3,
               false_pub=false_pub, false_trust=false_trust, tracks=n_tracks / (frames - warm))
    return res


CAMERAS = {
    "phone": dict(res="1920x1080", hfov=70.0, jpeg=None, blur=0.8, noise=3.0, floor=150.0),
    "d455": dict(res="1280x800", hfov=87.0, jpeg=95, blur=1.1, noise=2.0, floor=200.0),
}


def main():
    ap = argparse.ArgumentParser(description="shape_tracker synthetic benchmark")
    ap.add_argument("--camera", choices=CAMERAS, default="phone")
    ap.add_argument("--dist", type=float, nargs="*", help="camera-to-marker distances (m)")
    ap.add_argument("--res", nargs="*", help="WxH, e.g. 1920x1080 (default: the camera's)")
    ap.add_argument("--frames", type=int, default=240)
    ap.add_argument("--speed", type=float, default=0.8, help="fastest drone speed, m/s")
    ap.add_argument("--hfov", type=float)
    ap.add_argument("--stripes", type=int, default=8)
    ap.add_argument("--search-scale", type=int, default=2)
    ap.add_argument("--skip", action="store_true", help="half-res search by skipping pixels, not averaging")
    ap.add_argument("--expect", type=int, default=0, help="drones expected (slows the search once all are tracked)")
    ap.add_argument("--noise", type=float)
    ap.add_argument("--exposure-ms", type=float, default=6.0)
    ap.add_argument("--marker-mm", type=float, default=76.0)
    ap.add_argument("--clutter", action="store_true", help="tape, paper, cables, a person, WhyCon rings on the floor")
    ap.add_argument("--foreign", type=int, default=0, help="extra drones carrying WhyCon markers (no front dot)")
    ap.add_argument("--no-gate", action="store_true", help="no world-height gate on new candidates")
    ap.add_argument("--no-dot-gate", action="store_true", help="publish without seeing the front dot or a clean ring")
    ap.add_argument("--decoys", type=int, default=0, help="extra drones carrying our markers printed in red / blue")
    ap.add_argument("--no-colour", action="store_true", help="give the tracker luma only (no ink colour check)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--margin", type=float, help="white border around shape and dot, in R (markers.pdf: ~0.08)")
    ap.add_argument("--save", help="write frame 30 of the first case as an image")
    a = ap.parse_args()
    cam = CAMERAS[a.camera]
    hfov = a.hfov or cam["hfov"]
    noise = cam["noise"] if a.noise is None else a.noise
    card = CARD if a.margin is None else (-1 - a.margin, 1 + a.margin, -1 - a.margin, DOT_DIST + DOT_R + a.margin)
    res = a.res or [cam["res"]]
    dists = a.dist or [3.0, 3.5]
    cases = [(d, tuple(int(v) for v in r.split("x"))) for r in res for d in dists]
    if not (a.dist or a.res) and a.camera == "phone":
        cases.append((3.5, (2560, 1440)))
    print(f"{a.frames} frames, 10 drones (0-{a.speed} m/s), camera {a.camera}, hfov {hfov}, "
          f"{a.exposure_ms} ms exposure, noise {noise}, jpeg {cam['jpeg']}, marker {a.marker_mm} mm, "
          f"clutter {a.clutter}, foreign {a.foreign}, decoys {a.decoys}{' (luma only)' if a.no_colour else ''}, height gate {not a.no_gate}, dot gate {not a.no_dot_gate}")
    print(f"{'dist':>4} {'res':>9} {'R px':>5} {'found':>6} {'ID ok':>6} {'ID bad':>6} {'lock':>5} "
          f"{'xy plane cm (p95)':>17} {'xy size':>7} {'z bias/sd cm':>12} {'yaw seen':>8} {'yaw deg (p95)':>13} "
          f"{'ms mean/p95/max':>16} {'kpx/frame':>9} {'tracks':>6} {'false pub':>9} {'false trust':>11}")
    for i, (d, sz) in enumerate(cases):
        st = Settings(stripes=a.stripes, search_scale=a.search_scale, expect=a.expect, search_bin=not a.skip,
                      marker_mm=a.marker_mm)
        if a.no_dot_gate:
            st.dot_confirm, st.ring_confirm, st.dot_timeout = 0, 0, 10 ** 9
        r = run(d, sz, a.frames, a.speed, hfov, seed=a.seed, save=a.save if i == 0 else None, stripes=a.stripes,
                card=card, settings=st, noise=noise, exposure=a.exposure_ms / 1000, clutter=a.clutter,
                foreign=a.foreign, jpeg=cam["jpeg"], blur=cam["blur"], r_m=a.marker_mm / 2000.0,
                floor_level=cam["floor"], gate=not a.no_gate, decoys=a.decoys, use_colour=not a.no_colour)
        lk = f"{r['lock_max']}" if r["lock_max"] is not None else f"{r['locked']}/10"
        print(f"{r['dist']:4.1f} {r['size']:>9} {r['r_px']:5.1f} {r['found']:6.1%} {r['id_ok']:6.1%} "
              f"{r['id_bad']:6.1%} {lk:>5} {r['xy_plane']:8.2f} ({r['xy_plane95']:5.2f}) {r['xy_size']:7.2f} "
              f"{r['z_bias']:+5.1f}/{r['z_sd']:4.1f} {r['yaw_rate']:8.0%} {r['yaw_med']:6.1f} ({r['yaw95']:5.1f}) "
              f"{r['ms']:5.2f}/{r['ms95']:4.1f}/{r['ms_max']:4.1f} {r['kpx']:9.1f} {r['tracks']:6.1f} "
              f"{r['false_pub']:9d} {r['false_trust']:11d}")


if __name__ == "__main__":
    main()
