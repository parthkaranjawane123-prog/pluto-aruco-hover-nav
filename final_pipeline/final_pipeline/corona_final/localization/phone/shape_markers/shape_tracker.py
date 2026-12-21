#!/usr/bin/env python3
"""Reference tracker for the shape markers (IDs 0-9, front dot for heading)."""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import socket
import sys
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

SHAPES = ("circle", "triangle", "square", "pentagon", "cross")
HOLE_SCALE = 0.5
INNER_SCALE = 0.2
DOT_DIST = 1.30
DOT_R = 0.16
CROSS_HALF_W = 0.4
CARD = (-1.08, 1.08, -1.08, 1.545)
MARKER_MM = 76.0


def shape_outline(shape: str, scale: float = 1.0, n_circle: int = 72) -> np.ndarray:
    if shape == "circle":
        t = np.linspace(0.0, 2 * np.pi, n_circle, endpoint=False)
    elif shape in ("triangle", "pentagon"):
        n = 3 if shape == "triangle" else 5
        t = np.pi / 2 + 2 * np.pi * np.arange(n) / n
    elif shape == "square":
        t = np.pi / 4 + np.pi / 2 * np.arange(4)
    elif shape == "cross":
        w = CROSS_HALF_W
        p = [[w, 1], [-w, 1], [-w, w], [-1, w], [-1, -w], [-w, -w], [-w, -1], [w, -1], [w, -w], [1, -w],
             [1, w], [w, w]]
        return np.array(p, np.float64) * scale
    else:
        raise ValueError(shape)
    return np.stack([np.cos(t), np.sin(t)], axis=1) * scale


def _poly_area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


UNIT_AREA = {s: (math.pi if s == "circle" else _poly_area(shape_outline(s))) for s in SHAPES}
HARM_REF = {"outer": (0.27, 0.14, 0.087), "hole": (0.25, 0.11, 0.07)}
CIRCLE_MAX = {"outer": 0.35, "hole": 0.5}
CROSS_A4 = {"outer": 0.20, "hole": 0.15}
CROSS_SOL = {"outer": 0.86, "hole": 0.92}
CORNER_R = {s: (math.hypot(1.0, CROSS_HALF_W) if s == "cross" else 1.0) for s in SHAPES}
RING_RATIO = (1.9, 4.5)


def tag_of(shape: str, inner: bool) -> int:
    return SHAPES.index(shape) + (5 if inner else 0)


def tag_parts(tag: int) -> tuple[str, bool]:
    return SHAPES[tag % 5], tag >= 5


@dataclass
class Settings:
    marker_mm: float = MARKER_MM
    stripes: int = 8
    max_markers: int = 10
    min_dist_m: float = 0.5
    max_dist_m: float = 4.5
    adapt_c: int = 12
    ring_black_frac: float = 0.75
    max_miss: int = 5
    confirm_hits: int = 2
    dot_confirm: int = 2
    ring_confirm: int = 3
    dot_timeout: int = 4
    id_fail_unlock: int = 3
    veto_frames: int = 45
    max_verify: int = 8
    veto_verify: int = 15
    lock_timeout: int = 30
    publish_untrusted: bool = False
    vote_window: int = 15
    lock_votes: int = 6
    lock_fast: int = 4
    lock_frac: float = 0.8
    verify_every: int = 10
    edge_margin: float = 1.6
    fps: float = 30.0
    search_scale: int = 2
    search_bin: bool = True
    expect: int = 0
    fleet: tuple = ()
    idle_search_every: int = 4
    ghost_frames: int = 30
    ghost_max_r: float = 5.0
    quiet_sweeps: int = 2
    max_speed: float = 2.0
    blur_px: float = 1.0


@dataclass
class Det:
    c: np.ndarray
    r_hole: float
    r_outer: float | None
    shape: str | None = None
    inner: bool | None = None
    inner_conf: float = 0.0
    dot: np.ndarray | None = None
    dot_conf: float = 0.0
    dot_src: str = ""
    fold: tuple | None = None
    levels: tuple | None = None
    ring_ok: bool = False
    ring_ratio: float = 0.0
    r_side: float | None = None
    ink_frac: float = 0.0
    band_px: np.ndarray | None = None
    paper_px: np.ndarray | None = None


def harmonics(pts, c, r_max=None):
    v = pts - c
    r = np.hypot(v[:, 0], v[:, 1])
    th = np.arctan2(v[:, 1], v[:, 0])
    dth = np.abs((np.roll(th, -1) - np.roll(th, 1) + np.pi) % (2 * np.pi) - np.pi) * 0.5
    if r_max is not None:
        dth = dth * (r < r_max)
    w = dth * r
    c0 = w.sum()
    if c0 <= 0:
        return None, 0.0
    amps = [2.0 * abs(np.sum(w * np.exp(-1j * k * th))) / c0 for k in (3, 4, 5)]
    return amps, float(dth.sum() / (2 * np.pi))


def classify(cnt, c, kind="outer", r_max=None):
    pts = cnt.reshape(-1, 2).astype(np.float64)
    amps, cover = harmonics(pts, c, r_max)
    if amps is None or cover < 0.75:
        return None
    a = cv2.contourArea(cnt)
    hull_a = cv2.contourArea(cv2.convexHull(cnt))
    sol = a / hull_a if hull_a > 0 else 0.0
    if r_max is None and (sol < CROSS_SOL[kind] or amps[1] > CROSS_A4[kind]):
        if amps[1] > 0.6 * CROSS_A4[kind]:
            return "cross"
    elif r_max is not None and amps[1] > CROSS_A4[kind]:
        return "cross"
    norm = [amps[i] / HARM_REF[kind][i] for i in range(3)]
    i = int(np.argmax(norm))
    if norm[i] < CIRCLE_MAX[kind]:
        return "circle"
    srt = sorted(norm)
    if srt[-2] > 0.7 * srt[-1]:
        return None
    return ("triangle", "square", "pentagon")[i]


FOLD = {"triangle": (3, 0.0), "square": (4, math.pi / 4), "pentagon": (5, 0.0), "cross": (4, 0.0)}


def fold_angle(cnt, c, shape, r_max=None):
    if shape not in FOLD:
        return None
    n, offset = FOLD[shape]
    p = cnt.reshape(-1, 2).astype(np.float64) - c
    r = np.hypot(p[:, 0], p[:, 1])
    th = np.arctan2(p[:, 1], p[:, 0])
    dth = np.abs((np.roll(th, -1) - np.roll(th, 1) + np.pi) % (2 * np.pi) - np.pi) * 0.5
    if r_max is not None:
        dth = dth * (r < r_max)
    ck = np.sum(dth * r * np.exp(-1j * n * th))
    if abs(ck) <= 0:
        return None
    return n, -math.atan2(ck.imag, ck.real) / n - offset


def _sample(img, pts):
    h, w = img.shape[:2]
    x = np.clip(np.rint(pts[:, 0]).astype(np.int32), 0, w - 1)
    y = np.clip(np.rint(pts[:, 1]).astype(np.int32), 0, h - 1)
    return img[y, x]


def _scaled(c, pts, k, edge=0.5):
    v = pts - c
    d = np.maximum(np.hypot(v[:, 0], v[:, 1]), 1e-6)
    return c + v * (k * np.maximum(d - edge, 0.1) / d)[:, None]


def _centroid(cnt):
    m = cv2.moments(cnt)
    if m["m00"] <= 0:
        p = cnt.reshape(-1, 2).astype(np.float64)
        return p.mean(axis=0), 0.0
    return np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]]), m["m00"]


def detect_region(g, off, r_range, threshold="otsu", block=51, adapt_c=12, need_id=True, want_dot=True,
                  ring_black_frac=0.75, beta_hint=-0.45, shape_hint=None, blobs=None):
    if isinstance(threshold, (int, float)):
        _, bw = cv2.threshold(g, float(threshold), 255, cv2.THRESH_BINARY_INV)
    elif threshold == "otsu":
        _, bw = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    else:
        bw = cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block, adapt_c)
    cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hier is None:
        return []
    hier = hier[0]
    r_lo, r_hi = r_range
    if blobs is not None:
        _dark_blobs(cnts, hier, r_lo, r_hi, np.asarray(off, np.float64), blobs)
    a_lo, a_hi = 0.25 * UNIT_AREA["triangle"] * (0.5 * r_lo) ** 2, 1.4 * math.pi * (0.5 * r_hi + 1.0) ** 2
    out = []
    dots = None
    off = np.asarray(off, np.float64)
    for i in range(len(cnts)):
        parent = hier[i][3]
        if parent == -1:
            continue
        hole = cnts[i]
        a_h = cv2.contourArea(hole)
        if not a_lo < a_h < a_hi or len(hole) < 6:
            continue
        c_h, _ = _centroid(hole)
        pts = hole.reshape(-1, 2).astype(np.float64)
        if len(pts) > 48:
            pts = pts[:: len(pts) // 48 + 1]
        band = _scaled(c_h, pts, 1.5)
        if np.mean(_sample(bw, band) > 0) < ring_black_frac:
            continue
        inside = _scaled(c_h, pts, 0.72)
        if np.mean(_sample(bw, inside) == 0) < 0.6:
            continue
        shape_h = shape_hint if (shape_hint and not need_id) else classify(hole, c_h, "hole")
        if shape_h:
            r_est = 2.0 * math.sqrt(a_h / UNIT_AREA[shape_h]) + 2.0 * beta_hint
        else:
            dh = np.hypot(*(hole.reshape(-1, 2) - c_h).T)
            r_est = 2.0 * (float(dh.max()) - 0.5)
        if not 0.7 * r_lo < r_est < 1.3 * r_hi:
            continue
        outer = cnts[parent]
        shape, r_outer, c, merged_dot, ring_ok = None, None, c_h, None, False
        r_outer_area = None
        single_hole = hier[hier[parent][2]][0] == -1
        a_o = cv2.contourArea(outer)
        if single_hole and a_o < 8.0 * a_h:
            po = outer.reshape(-1, 2).astype(np.float64)
            d = np.hypot(po[:, 0] - c_h[0], po[:, 1] - c_h[1])
            shp = shape_hint or shape_h
            r_far = (CORNER_R[shp] * math.sqrt(a_o / UNIT_AREA[shp]) if shp else 1.1 * r_est) + 1.0
            if d.max() < r_far:
                c_o, _ = _centroid(outer)
                if np.hypot(*(c_o - c_h)) < 0.12 * r_est and RING_RATIO[0] < a_o / max(a_h, 1.0) < RING_RATIO[1]:
                    shape = shape_h if (shape_hint and not need_id) else classify(outer, c_o, "outer")
                    if shape is not None:
                        r_outer = math.sqrt(a_o / UNIT_AREA[shape_hint or shape])
                        c = (2.0 * c_o + c_h) / 3.0
                        ring_ok = shape_h is None or shape_h == shape
            elif d.max() < 1.65 * r_est:
                if need_id or not shape_hint:
                    shape = classify(outer, c_h, "outer", r_max=r_far)
                    if shape and shape_h and shape != shape_h:
                        shape = None
                        shape_h = None
                far = d > r_far
                if far.sum() >= 2:
                    v = po[far] - c_h
                    ang = np.arctan2(v[:, 1], v[:, 0])
                    mc, ms = np.cos(ang).mean(), np.sin(ang).mean()
                    if math.hypot(mc, ms) > 0.85:
                        merged_dot = c_h + DOT_DIST * r_est * np.array([mc, ms]) / math.hypot(mc, ms)
        if shape is None:
            shape = shape_h
        size_shape = shape_hint or shape
        r_hole = 2.0 * math.sqrt(a_h / UNIT_AREA[size_shape]) if size_shape else r_est
        det = Det(c=c + off, r_hole=r_hole, r_outer=r_outer, shape=shape if need_id else None, ring_ok=ring_ok,
                  ring_ratio=a_o / max(a_h, 1.0) if single_hole else 0.0)
        if need_id and r_outer and size_shape in SIDES:
            so, sh = _side_fit_R(outer, SIDES[size_shape]), _side_fit_R(hole, SIDES[size_shape])
            if so and sh and abs(so / r_outer - 1) < 0.15 and abs(2 * sh / r_hole - 1) < 0.15:
                det.r_side = (2.0 * so + 2.0 * sh) / 3.0
        r_now = (2 * r_outer + r_hole) / 3 if r_outer else r_hole + 2 * beta_hint
        paper = _scaled(c_h, pts, 0.6)
        ws = np.sort(_sample(g, paper))
        bs = np.sort(_sample(g, band))
        white, black = float(ws[(9 * len(ws)) // 10]), float(bs[len(bs) // 10])
        if black > INK_RATIO_MAX * white:
            continue
        det.levels = (black, white)
        det.band_px, det.paper_px = band + off, paper + off
        if need_id and white - black > 20:
            det.ink_frac = _ink_inside(g, c_h, pts, white, black)
            det.inner = det.ink_frac > INK_INNER
            det.inner_conf = min(1.0, abs(det.ink_frac - INK_INNER) / INK_INNER)
        if want_dot:
            if dots is None:
                dots = _dot_candidates(cnts, hier, (0.3 * math.pi * (DOT_R * r_lo) ** 2,
                                                    2.5 * math.pi * (DOT_R * r_hi + 1.0) ** 2))
            best = None
            for p, a_c in dots:
                dist = math.hypot(p[0] - c[0], p[1] - c[1])
                err = abs(dist - DOT_DIST * r_now) / r_now
                a_rel = a_c / (math.pi * (DOT_R * r_now) ** 2)
                if err < 0.18 and 0.3 < a_rel < 2.5 and (best is None or err < best[0]) \
                        and _on_paper(g, c, p, r_now, white, black):
                    best = (err, p)
            if best is not None:
                det.dot, det.dot_conf, det.dot_src = best[1] + off, 1.0 - best[0] / 0.18 * 0.5, "blob"
            else:
                if size_shape in FOLD:
                    if r_outer:
                        det.fold = fold_angle(outer, c, size_shape)
                    elif single_hole and a_o < 8.0 * a_h:
                        det.fold = fold_angle(outer, c_h, size_shape, r_max=r_far)
                    else:
                        det.fold = fold_angle(hole, c_h, size_shape)
                p = None
                if white - black > 20:
                    p = _dot_dip(g, c, r_now, white, black, det.fold if size_shape in FOLD else None)
                if merged_dot is not None:
                    if p is not None:
                        b = math.atan2(merged_dot[1] - c[1], merged_dot[0] - c[0])
                        a = math.atan2(p[1] - c[1], p[0] - c[0])
                        if abs((a - b + math.pi) % (2 * math.pi) - math.pi) < 0.35:
                            det.dot, det.dot_conf, det.dot_src = p + off, 0.6, "bump"
                elif p is not None:
                    det.dot, det.dot_conf, det.dot_src = p + off, 0.5, "dip"
        out.append(det)
    return out


DOT_SEEN = ("blob", "bump")
INK_INNER = 0.12
INK_RATIO_MAX = 0.5
DIP_N = 48
CHROMA_MAX = 30.0
FOLD_YAW_CONF = 0.3
MAX_YAW_STEP = 0.35


def _bilinear(img, pts):
    h, w = img.shape[:2]
    x = np.clip(pts[:, 0], 0, w - 1.001)
    y = np.clip(pts[:, 1], 0, h - 1.001)
    x0, y0 = x.astype(np.int32), y.astype(np.int32)
    fx, fy = x - x0, y - y0
    i = img.astype(np.float32) if img.dtype != np.float32 else img
    return ((i[y0, x0] * (1 - fx) + i[y0, x0 + 1] * fx) * (1 - fy)
            + (i[y0 + 1, x0] * (1 - fx) + i[y0 + 1, x0 + 1] * fx) * fy)


SIDES = {"triangle": 3, "square": 4, "pentagon": 5}


def _side_fit_R(cnt, n):
    pts = cnt.reshape(-1, 2).astype(np.float64)
    if len(pts) < 4 * n:
        return None
    try:
        rough = cv2.approxPolyN(cv2.convexHull(cnt), n).reshape(-1, 2).astype(np.float64)
    except cv2.error:
        return None
    if len(rough) != n:
        return None
    lines = []
    for k in range(n):
        a, b = rough[k], rough[(k + 1) % n]
        ab = b - a
        L2 = float(ab @ ab)
        if L2 < 4.0:
            return None
        t = (pts - a) @ ab / L2
        dist = np.abs((pts - a) @ np.array([-ab[1], ab[0]])) / math.sqrt(L2)
        sel = pts[(t > 0.2) & (t < 0.8) & (dist < 2.0)]
        if len(sel) < 3:
            return None
        m = sel.mean(axis=0)
        w, v = np.linalg.eigh(np.cov((sel - m).T))
        lines.append((m, v[:, 1]))
    vert = []
    for k in range(n):
        (p1, d1), (p2, d2) = lines[k - 1], lines[k]
        A = np.array([d1, -d2]).T
        if abs(np.linalg.det(A)) < 1e-6:
            return None
        s = np.linalg.solve(A, p2 - p1)
        vert.append(p1 + s[0] * d1)
    vert = np.array(vert)
    return float(np.mean(np.hypot(*(vert - vert.mean(axis=0)).T)))


CORNER_C = {"circle": 1.01, "triangle": 3.02, "square": 1.73, "pentagon": 1.42, "cross": 1.27}


def _on_paper(g, c, p, r, white, black):
    u = (p - c) / max(math.hypot(*(p - c)), 1e-6)
    t = np.array([-u[1], u[0]])
    pts = np.array([p + 0.32 * r * t, p - 0.32 * r * t, p + 0.28 * r * t - 0.15 * r * u, p - 0.28 * r * t - 0.15 * r * u])
    return bool(np.all(_bilinear(g, pts) >= black + 0.55 * (white - black)))


def _ink_inside(g, c_h, pts, white, black, k=0.6):
    poly = _scaled(c_h, pts, k)
    h, w = g.shape[:2]
    x0, y0 = max(0, int(poly[:, 0].min())), max(0, int(poly[:, 1].min()))
    x1, y1 = min(w, int(poly[:, 0].max()) + 2), min(h, int(poly[:, 1].max()) + 2)
    if x1 - x0 < 1 or y1 - y0 < 1:
        return 0.0
    mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
    cv2.fillPoly(mask, [np.round((poly - (x0, y0)) * 16).astype(np.int32)], 1, cv2.LINE_8, 4)
    n = int(mask.sum())
    if n == 0:
        return 0.0
    ink = np.clip((white - g[y0:y1, x0:x1].astype(np.float32)) / (white - black), 0.0, 1.0)
    return float((ink * mask).sum() / n)


def _dot_dip(g, c, r, white, black, fold=None):
    th = np.arange(DIP_N) * (2 * np.pi / DIP_N)
    ring = c + DOT_DIST * r * np.stack([np.cos(th), np.sin(th)], 1)
    p = _bilinear(g, ring)
    i = int(np.argmin(p))
    span = white - black
    depth = (white - p[i]) / span
    flank = (white - min(p[(i - 5) % DIP_N], p[(i + 5) % DIP_N])) / span
    if depth < (0.2 if fold else 0.35) or flank > 0.5 * depth or flank > 0.3:
        return None
    if fold is not None:
        n, a = fold
        step = 2 * np.pi / n
        off = (th[i] - a + 0.5 * step) % step - 0.5 * step
        if abs(off) > 0.3:
            return None
        others = c + DOT_DIST * r * np.stack([np.cos(th[i] + step * np.arange(1, n)),
                                               np.sin(th[i] + step * np.arange(1, n))], 1)
        if (float(_bilinear(g, others).min()) - p[i]) / span < 0.5 * depth:
            return None
    pm, p0, pp = p[(i - 1) % DIP_N], p[i], p[(i + 1) % DIP_N]
    den = pm - 2 * p0 + pp
    di = 0.5 * (pm - pp) / den if den > 1e-6 else 0.0
    a = (i + float(np.clip(di, -0.5, 0.5))) * 2 * np.pi / DIP_N
    return c + DOT_DIST * r * np.array([math.cos(a), math.sin(a)])


def _dark_blobs(cnts, hier, r_lo, r_hi, off, out):
    a_lo, a_hi = 0.6 * r_lo * r_lo, 3.2 * (r_hi + 1.0) ** 2
    for i in range(len(cnts)):
        if hier[i][3] != -1:
            continue
        c = cnts[i]
        if len(c) < 6:
            continue
        a = cv2.contourArea(c)
        if not a_lo < a < a_hi:
            continue
        x, y, w, h = cv2.boundingRect(c)
        lo, hi = min(w, h), max(w, h)
        if lo < 1.2 * r_lo or hi > 3.2 * r_hi + 2 or hi > 2.0 * lo:
            continue
        out.append((np.array([x + 0.5 * w, y + 0.5 * h]) + off, 0.5 * lo))


def _dot_candidates(cnts, hier, area_range):
    res = []
    for j in range(len(cnts)):
        if hier[j][3] != -1 or hier[j][2] != -1:
            continue
        cj = cnts[j]
        if len(cj) > 80:
            continue
        a = cv2.contourArea(cj) + 0.5 * cv2.arcLength(cj, True) + 1.0
        if not area_range[0] < a < area_range[1]:
            continue
        p, _ = _centroid(cj)
        res.append((p, a))
    return res


@dataclass
class Ghost:
    c: np.ndarray
    r: float
    tag: int
    tid: int
    level: float | None
    contrast: float
    beta: float
    frame: int


@dataclass
class Track:
    tid: int
    c: np.ndarray
    r: float
    v: np.ndarray = field(default_factory=lambda: np.zeros(2))
    beta: float = -0.45
    votes: collections.deque = field(default_factory=lambda: collections.deque(maxlen=15))
    tag: int = -1
    hits: int = 0
    miss: int = 0
    last_hit: int = 0
    det: Det | None = None
    phi: float | None = None
    level: float | None = None
    contrast: float = 0.0
    dot_hits: int = 0
    ring_hits: int = 0
    born: int = 0
    id_ok: int = -10**9
    id_fail: int = 0
    reread: bool = False
    suspect: bool = False
    anchor_phi: float | None = None
    blur2: float = 0.0
    blur_n: int = 0
    anchor_frame: int = -10**9
    r_hist: collections.deque = field(default_factory=lambda: collections.deque(maxlen=5))
    phi_frame: int = -10**9


class ShapeTracker:
    def __init__(self, size_px, f_px, settings: Settings | None = None):
        self.W, self.H = size_px
        self.s = settings or Settings()
        r_m = self.s.marker_mm / 2000.0
        self.r_min = f_px * r_m / self.s.max_dist_m
        self.r_max = f_px * r_m / self.s.min_dist_m
        self.block = int(4 * self.r_max) | 1
        self.fleet = frozenset(self.s.fleet)
        self.tracks: list[Track] = []
        self.next_id = 0
        self.frame = 0
        self.ms = {"track": 0.0, "search": 0.0}
        self.px = {"track": 0, "search": 0}
        self.ghosts: list[Ghost] = []
        self.veto: dict[tuple, int] = {}
        self.plausible = None
        self.blur2 = self.s.blur_px ** 2
        self.blur_n = 0

    def step(self, gray, color=None):
        self.frame += 1
        self.color = color
        self.px = {"track": 0, "search": 0}
        t0 = time.perf_counter()
        for tr in list(self.tracks):
            self._track_one(gray, tr)
        self._ghosts(gray)
        t1 = time.perf_counter()
        self._search(gray)
        self._dedupe()
        t2 = time.perf_counter()
        self.ms = {"track": (t1 - t0) * 1e3, "search": (t2 - t1) * 1e3}
        self._resolve_tags()
        self._prune()
        return [t for t in self.tracks if t.last_hit == self.frame and self.confirmed(t)
                and (t.tag >= 0 or self.s.publish_untrusted) and (not self.fleet or t.tag < 0 or t.tag in self.fleet)]

    def _track_one(self, gray, tr: Track):
        H, W = gray.shape
        pred = tr.c + tr.v * (self.frame - tr.last_hit)
        speed = float(np.hypot(*tr.v))
        slack = tr.r / (self.s.marker_mm / 2000.0) * self.s.max_speed / self.s.fps if tr.hits < 2 else 1.5 * speed
        half = (1.65 * tr.r + slack + 4) * (1.4 ** min(tr.miss, 3))
        gate = max(0.8 * tr.r, 2.0 * speed + 0.5 * tr.r) if tr.hits >= 2 else slack + 0.8 * tr.r
        x0, x1 = int(max(0, pred[0] - half)), int(min(W, pred[0] + half + 1))
        y0, y1 = int(max(0, pred[1] - half)), int(min(H, pred[1] + half + 1))
        best = None
        if x1 - x0 > 8 and y1 - y0 > 8:
            locked = tr.tag >= 0
            need_id = (not locked or tr.miss > 0 or tr.reread or tr.id_fail > 0 or tr.suspect
                       or self.frame % self.s.verify_every == tr.tid % self.s.verify_every)
            th = tr.level if tr.level is not None else "otsu"
            self.px["track"] += (x1 - x0) * (y1 - y0)
            dets = detect_region(gray[y0:y1, x0:x1], (x0, y0), (0.7 * tr.r, 1.4 * tr.r), th,
                                 need_id=need_id, want_dot=True, ring_black_frac=self.s.ring_black_frac,
                                 beta_hint=tr.beta, shape_hint=tag_parts(tr.tag)[0] if locked else None)
            for d in dets:
                if tr.contrast and (d.levels is None or d.levels[1] - d.levels[0] < 0.5 * tr.contrast):
                    continue
                if locked and tr.miss > 0 and (d.shape is None or d.inner is None
                                               or tag_of(d.shape, d.inner) != tr.tag):
                    continue
                e = float(np.hypot(*(d.c - pred)))
                if locked and need_id and d.shape is not None and d.inner is not None and tag_of(d.shape, d.inner) != tr.tag:
                    e += gate
                if e < gate * (1.4 ** min(tr.miss, 3)) and (best is None or e < best[0]):
                    best = (e, d)
        if best is None:
            tr.miss += 1
            if tr.miss > self.s.max_miss or (not self.confirmed(tr) and tr.miss >= 2):
                self.tracks.remove(tr)
                if tr.tag >= 0:
                    self.ghosts.append(Ghost(tr.c.copy(), tr.r, tr.tag, tr.tid, tr.level, tr.contrast,
                                             tr.beta, self.frame))
            return
        d = best[1]
        if need_id and not self._colour_ok(d):
            self.tracks.remove(tr)
            self._veto(d.c)
            return
        tr.suspect = locked and not (d.ring_ok or d.dot_src in DOT_SEEN)
        if locked and need_id:
            read = tag_of(d.shape, d.inner) if d.shape is not None and d.inner is not None else None
            if read == tr.tag:
                tr.id_ok, tr.id_fail = self.frame, 0
            elif read is not None or not (d.ring_ok or d.dot_src in DOT_SEEN):
                tr.id_fail += 1
                if tr.id_fail >= self.s.id_fail_unlock:
                    tr.tag, tr.id_fail, tr.reread = -1, 0, False
                    tr.votes.clear()
                    tr.born = self.frame
        self._update(tr, d)

    def _colour_ok(self, d: Det) -> bool:
        col = getattr(self, "color", None)
        if col is None or d.band_px is None or d.paper_px is None:
            return True
        H, W = col.shape[:2]

        def chroma(px):
            x = np.clip(np.rint(px[:, 0]).astype(np.int32), 0, W - 1)
            y = np.clip(np.rint(px[:, 1]).astype(np.int32), 0, H - 1)
            b, g, r = col[y, x].astype(np.float32).mean(axis=0)
            yy = 0.114 * b + 0.587 * g + 0.299 * r
            return np.array([r - yy, b - yy]), yy
        ci, yi = chroma(d.band_px)
        cp, yp = chroma(d.paper_px)
        return float(np.hypot(*(ci - cp * yi / max(yp, 1.0)))) < CHROMA_MAX

    VETO_CELL = 24

    def _veto(self, c, frames=None):
        k = (int(c[0]) // self.VETO_CELL, int(c[1]) // self.VETO_CELL)
        self.veto[k] = self.frame + (self.s.veto_frames if frames is None else frames)

    def _vetoed(self, c) -> bool:
        k = (int(c[0]) // self.VETO_CELL, int(c[1]) // self.VETO_CELL)
        return self.veto.get(k, -1) >= self.frame

    def _prune(self):
        for t in list(self.tracks):
            age = self.frame - t.born
            if (t.dot_hits == 0 and t.ring_hits == 0 and age >= self.s.dot_timeout) \
                    or (t.tag < 0 and age >= self.s.lock_timeout):
                self.tracks.remove(t)
                self._veto(t.c)
        if len(self.veto) > 512:
            self.veto = {k: v for k, v in self.veto.items() if v >= self.frame}

    def _ghosts(self, gray):
        H, W = gray.shape
        keep = []
        for g in self.ghosts:
            age = self.frame - g.frame
            if any(t.tag == g.tag for t in self.tracks):
                continue
            if age > self.s.ghost_frames:
                if g.tag not in self.fleet:
                    continue
                if self.frame % 4:
                    keep.append(g)
                    continue
            px_per_m = g.r / (self.s.marker_mm / 2000.0)
            half = min(1.65 * g.r + px_per_m * self.s.max_speed * age / self.s.fps + 4,
                       self.s.ghost_max_r * g.r + 8)
            x0, x1 = int(max(0, g.c[0] - half)), int(min(W, g.c[0] + half + 1))
            y0, y1 = int(max(0, g.c[1] - half)), int(min(H, g.c[1] + half + 1))
            if x1 - x0 < 8 or y1 - y0 < 8:
                keep.append(g)
                continue
            self.px["track"] += (x1 - x0) * (y1 - y0)
            dets = detect_region(gray[y0:y1, x0:x1], (x0, y0), (0.7 * g.r, 1.4 * g.r),
                                 g.level if g.level is not None else "otsu", need_id=True, want_dot=True,
                                 ring_black_frac=self.s.ring_black_frac, beta_hint=g.beta)
            hit = None
            for d in dets:
                if d.shape is None or d.inner is None or tag_of(d.shape, d.inner) != g.tag:
                    continue
                if g.contrast and (d.levels is None or d.levels[1] - d.levels[0] < 0.5 * g.contrast):
                    continue
                if any(np.hypot(*(d.c - t.c)) < 1.5 * t.r for t in self.tracks) or not self._colour_ok(d):
                    continue
                if hit is None or np.hypot(*(d.c - g.c)) < np.hypot(*(hit.c - g.c)):
                    hit = d
            if hit is None:
                keep.append(g)
                continue
            tr = Track(tid=g.tid, c=hit.c, r=self.r_of(hit, g.beta), beta=g.beta,
                       votes=collections.deque([g.tag] * self.s.lock_fast, maxlen=self.s.vote_window),
                       tag=g.tag, last_hit=self.frame, hits=self.s.confirm_hits - 1, level=g.level,
                       contrast=g.contrast, dot_hits=self.s.dot_confirm, born=self.frame)
            self._update(tr, hit)
            self.tracks.append(tr)
        self.ghosts = keep

    def _update(self, tr: Track, d: Det):
        gap = self.frame - tr.last_hit
        if tr.hits and gap > 0:
            tr.v = 0.5 * tr.v + 0.5 * (d.c - tr.c) / gap
        if d.r_outer:
            b = (d.r_outer - d.r_hole) / 3.0
            if abs(b) < 0.25 * d.r_outer:
                tr.beta = 0.8 * tr.beta + 0.2 * b
        r = self.r_of(d, tr.beta)
        tr.r = r if not tr.hits else 0.7 * tr.r + 0.3 * r
        tr.r_hist.append(r)
        shp = tag_parts(tr.tag)[0] if tr.tag >= 0 else d.shape
        if d.r_side is not None and d.r_outer and shp in SIDES and r >= 6.0:
            s2 = (1.0 - r / d.r_side) * d.r_side ** 2 / CORNER_C[shp]
            if -1.0 < s2 < 9.0:
                s2 = max(s2, 0.0)
                tr.blur_n += 1
                k = max(0.1, 1.0 / tr.blur_n)
                tr.blur2 = (1 - k) * tr.blur2 + k * s2
                self.blur_n += 1
                k = max(0.05, 1.0 / self.blur_n)
                self.blur2 = (1 - k) * self.blur2 + k * s2
        tr.c = d.c
        tr.hits += 1
        tr.miss = 0
        tr.last_hit = self.frame
        tr.det = d
        was = self.confirmed(tr)
        if d.dot is not None and d.dot_src in DOT_SEEN:
            tr.dot_hits += 1
        if d.ring_ok:
            tr.ring_hits += 1
        if d.levels and d.levels[1] - d.levels[0] > 30:
            mid = 0.5 * (d.levels[0] + d.levels[1])
            tr.level = mid if tr.level is None else 0.7 * tr.level + 0.3 * mid
            con = d.levels[1] - d.levels[0]
            tr.contrast = con if not tr.contrast else 0.8 * tr.contrast + 0.2 * con
        self._heading(tr, d)
        if d.shape is not None and d.inner is not None:
            tr.votes.append(tag_of(d.shape, d.inner))
        was_tag = tr.tag
        tr.tag = self._locked_tag(tr)
        if tr.tag >= 0 and was_tag != tr.tag:
            tr.id_ok, tr.id_fail = self.frame, 0
        if not was and self.confirmed(tr):
            self.quiet = 0

    def _heading(self, tr: Track, d: Det):
        if d.dot is not None:
            phi = math.atan2(d.dot[1] - d.c[1], d.dot[0] - d.c[0])
            gap = self.frame - tr.phi_frame
            if d.dot_src in ("dip", "bump") and tr.phi is not None and gap <= 10 \
                    and abs((phi - tr.phi + math.pi) % (2 * math.pi) - math.pi) > MAX_YAW_STEP * gap:
                d.dot, d.dot_src, d.dot_conf = None, "", 0.0
            else:
                tr.phi = phi
                tr.phi_frame = self.frame
                if d.dot_src == "blob":
                    tr.anchor_phi, tr.anchor_frame = phi, self.frame
                else:
                    ga = self.frame - tr.anchor_frame
                    if tr.anchor_phi is not None and ga <= 10 and \
                            abs((phi - tr.anchor_phi + math.pi) % (2 * math.pi) - math.pi) <= MAX_YAW_STEP * ga:
                        tr.anchor_phi, tr.anchor_frame = phi, self.frame
                    else:
                        d.dot_conf = FOLD_YAW_CONF
                return
        if d.fold is None or tr.phi is None or self.frame - tr.phi_frame > 60:
            return
        n, a = d.fold
        step = 2 * math.pi / n
        k = round((tr.phi - a) / step)
        phi = a + k * step
        if abs((phi - tr.phi + math.pi) % (2 * math.pi) - math.pi) > 0.35 * step:
            return
        tr.phi = phi
        r = self.r_of(d, tr.beta)
        d.dot = d.c + DOT_DIST * r * np.array([math.cos(phi), math.sin(phi)])
        d.dot_conf = FOLD_YAW_CONF
        d.dot_src = "fold"

    def confirmed(self, tr: Track) -> bool:
        return tr.hits >= self.s.confirm_hits and (tr.dot_hits >= self.s.dot_confirm
                                                   or tr.ring_hits >= self.s.ring_confirm)

    def r_pub(self, tr: Track) -> float:
        r = float(np.median(tr.r_hist))
        shp = tag_parts(tr.tag)[0] if tr.tag >= 0 else None
        if shp in CORNER_C:
            b2 = tr.blur2 if tr.blur_n >= 3 else self.blur2
            r /= max(1.0 - CORNER_C[shp] * b2 / (r * r), 0.8)
        return r

    @staticmethod
    def r_of(d: Det, beta: float) -> float:
        return (2.0 * d.r_outer + d.r_hole) / 3.0 if d.r_outer else d.r_hole + 2.0 * beta

    def _locked_tag(self, tr: Track) -> int:
        if not tr.votes or not self.confirmed(tr):
            return -1
        top, n = collections.Counter(tr.votes).most_common(1)[0]
        if tr.tag >= 0 and tr.votes.count(tr.tag) >= 0.5 * len(tr.votes):
            return tr.tag
        if n >= self.s.lock_votes and n >= self.s.lock_frac * len(tr.votes):
            return top
        if n == len(tr.votes) >= self.s.lock_fast:
            return top
        return -1

    def tag_conf(self, tr: Track) -> float:
        if not tr.votes:
            return 0.0
        if tr.tag < 0:
            top, n = collections.Counter(tr.votes).most_common(1)[0]
            return min(0.79, n / len(tr.votes))
        if getattr(tr, "tag_clash", False):
            return 0.5
        return max(0.8, tr.votes.count(tr.tag) / len(tr.votes))

    def _resolve_tags(self):
        by = collections.defaultdict(list)
        for t in self.tracks:
            t.tag_clash = False
            if t.tag >= 0:
                by[t.tag].append(t)
        for ts in by.values():
            if len(ts) < 2:
                for t in ts:
                    t.reread = False
                continue
            ts.sort(key=lambda t: (t.id_ok, t.hits), reverse=True)
            ts[0].reread = False
            for t in ts[1:]:
                t.tag_clash, t.reread = True, True

    def _missing(self):
        if not self.fleet:
            return set()
        return set(self.fleet) - {t.tag for t in self.tracks if t.tag >= 0 and self.confirmed(t)}

    def _border(self, gray, lost):
        H, W = gray.shape
        q = self.s.search_scale
        rs = [g.r for g in self.ghosts if g.tag in lost]
        rb = float(np.clip(max(rs) if rs else self.r_min, self.r_min, self.r_max))
        d = int(min(5.0 * rb, H / 2))
        stripe = W * (math.ceil(H / max(1, self.s.stripes)) + int(3.4 * self.r_max))
        if 2 * d * (W + H) > 1.1 * stripe:
            q *= 2
        r_lo, r_hi = max(self.r_min, 0.6 * rb), min(self.r_max, 1.6 * rb)
        noms = []
        for x0, y0, x1, y1 in ((0, 0, W, d), (0, H - d, W, H), (0, d, d, H - d), (W - d, d, W, H - d)):
            g = gray[y0:y1, x0:x1]
            for _ in range(int(round(math.log2(q)))):
                g = cv2.resize(g, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA) if self.s.search_bin \
                    else np.ascontiguousarray(g[::2, ::2])
            if min(g.shape) < 8:
                continue
            self.px["search"] += g.size
            blobs = []
            holes = detect_region(g, (0, 0), (r_lo / q, r_hi / q), "adaptive", max(3, int(4 * r_hi / q) | 1),
                                  self.s.adapt_c, need_id=False, want_dot=False, ring_black_frac=0.6, blobs=blobs)
            off = np.array([x0, y0], np.float64)
            noms += [(dt.c * q + off, self.r_of(dt, -0.45 / q) * q) for dt in holes]
            noms += [(c * q + off, r * q) for c, r in blobs]
        return noms

    def _check(self, gray, noms):
        dets = []
        for c, r in noms:
            if len(dets) >= self.s.max_verify:
                break
            if any(np.hypot(*(c - t.c)) < 1.5 * t.r for t in self.tracks) or self._vetoed(c) \
                    or any(np.hypot(*(c - d.c)) < r for d in dets):
                continue
            d = self._verify(gray, c, r)
            if d is None:
                self._veto(c, self.s.veto_verify)
            else:
                dets.append(d)
        return dets

    def _adopt(self, dets, missing):
        for d in dets:
            if any(np.hypot(*(d.c - t.c)) < 1.5 * t.r for t in self.tracks):
                continue
            if not d.ring_ok and (d.dot is None or d.dot_src not in DOT_SEEN):
                continue
            r = self.r_of(d, -0.45)
            n_conf = sum(self.confirmed(t) for t in self.tracks)
            if self._near_edge(d.c, r) or n_conf >= self.s.max_markers or self._vetoed(d.c):
                continue
            if not self._colour_ok(d):
                self._veto(d.c)
                continue
            if self.plausible is not None and not self.plausible(d.c, r):
                self._veto(d.c)
                continue
            tag = tag_of(d.shape, d.inner) if d.shape is not None and d.inner is not None else -1
            g = next((g for g in self.ghosts if g.tag == tag), None) if tag in missing else None
            if g is not None and d.ring_ok and d.dot is not None and d.dot_src in DOT_SEEN:
                tr = Track(tid=g.tid, c=d.c, r=r, beta=g.beta,
                           votes=collections.deque([tag] * self.s.lock_fast, maxlen=self.s.vote_window),
                           tag=tag, last_hit=self.frame, hits=self.s.confirm_hits - 1, level=g.level,
                           contrast=g.contrast, dot_hits=self.s.dot_confirm, born=self.frame)
                missing.discard(tag)
            else:
                tr = Track(tid=self.next_id, c=d.c, r=r, votes=collections.deque(maxlen=self.s.vote_window),
                           last_hit=self.frame, born=self.frame)
                self.next_id += 1
            self._update(tr, d)
            self.tracks.append(tr)

    def _search(self, gray):
        H, W = gray.shape
        n = max(1, self.s.stripes)
        n_tracks = sum(self.confirmed(t) for t in self.tracks)
        if n_tracks < getattr(self, "n_tracks_seen", 0):
            self.quiet = 0
        self.n_tracks_seen = n_tracks
        missing = self._missing()
        if self.fleet:
            idle = not missing
        elif self.s.expect:
            idle = sum(self.confirmed(t) for t in self.tracks) >= self.s.expect
        else:
            idle = getattr(self, "quiet", 0) >= self.s.quiet_sweeps * n
        if idle and self.frame % self.s.idle_search_every:
            return
        self.n_search = getattr(self, "n_search", 0) + 1
        self.quiet = getattr(self, "quiet", 0) + 1
        lost = missing & {g.tag for g in self.ghosts}
        if lost and self.n_search % 2 == 0 and self.s.search_scale > 1:
            self._adopt(self._check(gray, self._border(gray, lost)), missing)
            return
        self.n_rot = getattr(self, "n_rot", 0) + 1
        k = self.n_rot % n
        sh = int(math.ceil(H / n))
        overlap = int(3.4 * self.r_max)
        y0 = max(0, k * sh - overlap // 2)
        y1 = min(H, (k + 1) * sh + overlap // 2)
        q = self.s.search_scale
        if q > 1:
            if self.s.search_bin:
                g = cv2.resize(gray[y0:y1], None, fx=1 / q, fy=1 / q, interpolation=cv2.INTER_AREA)
            else:
                g = np.ascontiguousarray(gray[y0:y1:q, ::q])
            blobs = []
            holes = detect_region(g, (0, 0), (self.r_min / q, self.r_max / q), "adaptive",
                                  int(self.block / q) | 1, self.s.adapt_c, need_id=False, want_dot=False,
                                  ring_black_frac=0.6, blobs=blobs)
            noms = [(d.c * q + (0, y0), self.r_of(d, -0.45 / q) * q) for d in holes]
            noms += [(c * q + (0, y0), r * q) for c, r in blobs]
            self.px["search"] += g.size
            dets = self._check(gray, noms)
        else:
            g = gray[y0:y1]
            dets = detect_region(g, (0, y0), (self.r_min, self.r_max), "adaptive", self.block,
                                 self.s.adapt_c, need_id=True, want_dot=True,
                                 ring_black_frac=self.s.ring_black_frac)
            self.px["search"] += g.size
        self._adopt(dets, missing)

    def _verify(self, gray, c, r):
        H, W = gray.shape
        half = 1.9 * r + 4
        x0, x1 = int(max(0, c[0] - half)), int(min(W, c[0] + half + 1))
        y0, y1 = int(max(0, c[1] - half)), int(min(H, c[1] + half + 1))
        if x1 - x0 < 8 or y1 - y0 < 8:
            return None
        self.px["search"] += (x1 - x0) * (y1 - y0)
        dets = detect_region(gray[y0:y1, x0:x1], (x0, y0), (max(self.r_min, 0.6 * r), min(self.r_max, 1.7 * r)),
                             "otsu", need_id=True, want_dot=True, ring_black_frac=self.s.ring_black_frac)
        dets = [d for d in dets if np.hypot(*(d.c - c)) < max(r, 4.0)]
        return min(dets, key=lambda d: np.hypot(*(d.c - c))) if dets else None

    def _near_edge(self, c, r):
        m = self.s.edge_margin * r
        return c[0] < m or c[1] < m or c[0] > self.W - m or c[1] > self.H - m

    def _dedupe(self):
        keep = []
        for t in sorted(self.tracks, key=lambda t: -t.hits):
            if all(np.hypot(*(t.c - k.c)) > 0.8 * min(t.r, k.r) for k in keep):
                keep.append(t)
        self.tracks = [t for t in self.tracks if t in keep]


class Locator:

    def __init__(self, size_px, calib=None, floor=None, hfov_deg=70.0, cam_height=3.5):
        w, h = size_px
        if calib:
            c = np.load(calib)
            self.K, self.D = c["K"].astype(np.float64), c["D"].astype(np.float64)
            self.model = str(c["model"]) if "model" in c.files else "fisheye"
        else:
            f = (w / 2) / math.tan(math.radians(hfov_deg / 2))
            self.K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]], np.float64)
            self.D, self.model = np.zeros(5), "pinhole"
        if floor:
            fl = np.load(floor)
            self.R_wc, self.t_wc = fl["R_wc"].astype(np.float64), fl["t_wc"].astype(np.float64).reshape(3)
            self.cam_pos = fl["cam_pos"].astype(np.float64).reshape(3)
        else:
            self.R_wc = np.diag([1.0, -1.0, -1.0])
            self.cam_pos = np.array([0.0, 0.0, cam_height])
            self.t_wc = -self.R_wc @ self.cam_pos
        self.f = float(self.K[0, 0])

    def rays(self, uv):
        uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        if self.model in ("pinhole", "standard", "rational"):
            n = cv2.undistortPoints(uv, self.K, self.D, None, None, None,
                                    (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, 1e-10)).reshape(-1, 2)
        else:
            n = cv2.fisheye.undistortPoints(uv, self.K, self.D).reshape(-1, 2)
        v = np.concatenate([n, np.ones((len(n), 1))], axis=1)
        return v / np.linalg.norm(v, axis=1, keepdims=True)

    def locate(self, c_px, r_px, r_m, dot_px=None):
        c = np.asarray(c_px, np.float64)
        rays = self.rays([c, c + (r_px, 0), c - (r_px, 0), c + (0, r_px), c - (0, r_px)])
        ray_c = rays[0]
        half = 0.25 * sum(math.acos(float(np.clip(ray_c @ r, -1, 1))) for r in rays[1:])
        ray_w = self.R_wc.T @ ray_c
        half /= math.sqrt(max(abs(float(ray_w[2])), 0.3))
        dist = r_m / math.tan(half)
        xyz = self.cam_pos + ray_w * dist
        yaw = None
        if dot_px is not None:
            d_w = self.R_wc.T @ self.rays([dot_px])[0]
            if abs(d_w[2]) > 1e-6 and abs(ray_w[2]) > 1e-6:
                s = (xyz[2] - self.cam_pos[2]) / d_w[2]
                p = self.cam_pos + s * d_w
                yaw = math.atan2(p[1] - xyz[1], p[0] - xyz[0])
        return xyz, ray_w, yaw


def height_gate(loc: Locator, r_m: float, below_floor=0.4, below_camera=0.3):
    z_top = float(loc.cam_pos[2]) - below_camera

    def ok(c_px, r_px):
        z = loc.locate(c_px, r_px, r_m)[0][2]
        return -below_floor <= z <= z_top
    return ok


class Publisher:

    def __init__(self, target):
        h, p = target.rsplit(":", 1)
        self.addr = (h, int(p))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sid = os.urandom(4).hex()
        self.seq = 0

    def send(self, frame_no, t_capture, m_capture, cam_pos, markers):
        self.seq += 1
        pkt = {"v": 1, "seq": self.seq, "frame": frame_no, "t_capture": t_capture,
               "t_sent": time.time(), "sid": self.sid, "m_capture": m_capture, "m_sent": time.monotonic(),
               "cam_pos": [float(v) for v in cam_pos], "markers": markers, "src": "shape_tracker"}
        self.sock.sendto(json.dumps(pkt, separators=(",", ":")).encode(), self.addr)


def marker_entries(tracker: ShapeTracker, loc: Locator, tracks, r_m):
    out = []
    for t in tracks:
        d = t.det
        r_px = tracker.r_pub(t)
        xyz, ray, yaw = loc.locate(d.c, r_px, r_m, d.dot)
        m = {"id": t.tid, "px": [round(float(d.c[0]), 2), round(float(d.c[1]), 2)], "kind": "sharp",
             "xyz": [round(float(v), 4) for v in xyz], "ray": [round(float(v), 6) for v in ray],
             "tag": int(t.tag), "tag_conf": round(tracker.tag_conf(t), 3), "r_px": round(r_px, 2)}
        if yaw is not None:
            m["yaw"], m["yaw_conf"] = round(yaw, 4), round(d.dot_conf, 2)
        out.append(m)
    return out


class LatestFrame:

    def __init__(self, cap):
        self.cap, self.frame, self.t, self.m, self.n = cap, None, 0.0, 0.0, 0
        self.cv = threading.Condition()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            ok, f = self.cap.read()
            t, m = time.time(), time.monotonic()
            with self.cv:
                if not ok:
                    self.running = False
                else:
                    self.frame, self.t, self.m, self.n = f, t, m, self.n + 1
                self.cv.notify_all()

    def read(self, last_n):
        with self.cv:
            self.cv.wait_for(lambda: self.n != last_n or not self.running, timeout=2.0)
            if self.n == last_n:
                return None
            return self.frame, self.t, self.m, self.n


def draw(vis, tracks, tracker, entries):
    for t, e in zip(tracks, entries):
        c = tuple(int(v) for v in t.det.c)
        r = int(tracker.r_of(t.det, t.beta))
        col = (0, 255, 0) if e["tag_conf"] >= 0.8 else (0, 200, 255)
        cv2.circle(vis, c, r, col, 1)
        if t.det.dot is not None:
            cv2.arrowedLine(vis, c, tuple(int(v) for v in t.det.dot), col, 1, tipLength=0.25)
        txt = f"{e['tag'] if e['tag'] >= 0 else '?'}  z{e['xyz'][2]:.2f}"
        cv2.putText(vis, txt, (c[0] + r + 3, c[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--src", default="0", help="camera index, video file or stream URL")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--calib", help="camera_calib.npz (K, D, model)")
    ap.add_argument("--floor", help="floor_pose.npz (R_wc, t_wc, cam_pos)")
    ap.add_argument("--hfov", type=float, default=70.0, help="without --calib: horizontal field of view")
    ap.add_argument("--cam-height", type=float, default=3.5, help="without --floor: camera height (m)")
    ap.add_argument("--marker-mm", type=float, default=MARKER_MM,
                    help="printed width of the marker shape (circle ID 0 outer diameter), mm")
    ap.add_argument("--min-dist", type=float, default=0.5, help="closest camera-to-marker distance to search for (m)")
    ap.add_argument("--max-dist", type=float, default=4.5, help="farthest camera-to-marker distance (m)")
    ap.add_argument("--stripes", type=int, default=8)
    ap.add_argument("--expect", type=int, default=0, help="drones in the fleet (search slows once all are seen)")
    ap.add_argument("--fleet", default="", help="IDs known to be in the arena, e.g. 1,2,3,4: a lost one is looked "
                    "for (frame border first) until it is back, and gets its ID back at once")
    ap.add_argument("--search-scale", type=int, default=2, help="1 = search at full resolution")
    ap.add_argument("--udp", help="host:port for pose packets (127.0.0.1:8766 feeds the flight stack)")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--realtime", action="store_true", help="file source: drop frames to keep real time")
    a = ap.parse_args()

    src = int(a.src) if a.src.isdigit() else a.src
    cap = cv2.VideoCapture(src)
    live = isinstance(src, int) or "://" in str(src)
    if isinstance(src, int):
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        cap.set(cv2.CAP_PROP_FPS, a.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    ok, frame = cap.read()
    if not ok:
        sys.exit(f"cannot read from {a.src}")
    H, W = frame.shape[:2]
    loc = Locator((W, H), a.calib, a.floor, a.hfov, a.cam_height)
    if not a.calib:
        print(f"[warn] no --calib: pinhole, hfov {a.hfov} deg (f = {loc.f:.0f} px); positions approximate")
    fps = cap.get(cv2.CAP_PROP_FPS) or a.fps
    s = Settings(marker_mm=a.marker_mm, stripes=a.stripes, fps=fps if 1 < fps < 1000 else a.fps,
                 expect=a.expect, fleet=tuple(int(x) for x in a.fleet.split(",") if x.strip()),
                 search_scale=a.search_scale, min_dist_m=a.min_dist, max_dist_m=a.max_dist)
    tr = ShapeTracker((W, H), loc.f, s)
    r_m = a.marker_mm / 2000.0
    tr.plausible = height_gate(loc, r_m)
    print(f"{W}x{H}  marker R {tr.r_min:.1f}-{tr.r_max:.1f} px over {s.max_dist_m}-{s.min_dist_m} m")
    pub = Publisher(a.udp) if a.udp else None
    grab = LatestFrame(cap) if (live or a.realtime) else None
    n_last, t_print, stats = 0, time.time(), []
    t_cap, m_cap = time.time(), time.monotonic()
    while True:
        if grab:
            got = grab.read(n_last)
            if got is None:
                break
            frame, t_cap, m_cap, n_last = got
        elif n_last:
            ok, frame = cap.read()
            if not ok:
                break
            t_cap, m_cap = time.time(), time.monotonic()
        n_last += 0 if grab else 1
        t0 = time.perf_counter()
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        tracks = tr.step(gray, frame if frame.ndim == 3 else None)
        entries = marker_entries(tr, loc, tracks, r_m)
        if pub:
            pub.send(tr.frame, t_cap, m_cap, loc.cam_pos, entries)
        stats.append((time.perf_counter() - t0) * 1e3)
        if time.time() - t_print > 1.0:
            ms = np.array(stats)
            print(f"{len(ms) / (time.time() - t_print):5.1f} fps  {ms.mean():5.2f} ms/frame (max {ms.max():5.1f})  "
                  f"track {tr.ms['track']:.2f} search {tr.ms['search']:.2f}  | "
                  + "  ".join(f"#{e['tag']}:{e['xyz'][0]:+.2f},{e['xyz'][1]:+.2f},{e['xyz'][2]:.2f}"
                              + (f" {math.degrees(e['yaw']):+.0f}d" if "yaw" in e else "") for e in entries))
            t_print, stats = time.time(), []
        if a.show:
            vis = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            draw(vis, tracks, tr, entries)
            sc = min(1.0, 1280 / W)
            cv2.imshow("shape tracker (Esc quits)", cv2.resize(vis, None, fx=sc, fy=sc))
            if cv2.waitKey(1) == 27:
                break
    if grab:
        grab.running = False


if __name__ == "__main__":
    main()
