#!/usr/bin/env python3
import base64
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "shape_markers"))
import shape_tracker as st

SS = 8


def render(shape, yaw, r, size, rng, decoys, blocker):
    big = np.full((size * SS, size * SS), 40, np.uint8)
    c = np.array([size / 2, size / 2])
    u = np.array([math.cos(yaw), math.sin(yaw)])
    t = np.array([-u[1], u[0]])

    def to_px(p):
        q = c + r * (np.outer(p[:, 0], t) + np.outer(p[:, 1], u))
        return np.round(q * SS).astype(np.int32)
    x0, x1, y0, y1 = st.CARD
    card = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    cv2.fillPoly(big, [to_px(card)], 225)
    outer = st.shape_outline(shape)
    cv2.fillPoly(big, [to_px(outer)], 30)
    cv2.fillPoly(big, [to_px(outer * st.HOLE_SCALE)], 225)
    th = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    disc = np.stack([np.cos(th), np.sin(th)], 1)
    cv2.fillPoly(big, [to_px(np.array([0, st.DOT_DIST]) + st.DOT_R * disc)], 30)
    for _ in range(decoys):
        a = math.radians(rng.uniform(105, 140)) * rng.choice([-1, 1])
        rho = rng.uniform(1.2, 1.45)
        p = rho * np.array([math.sin(a), math.cos(a)])
        if rng.random() < 0.5:
            cv2.fillPoly(big, [to_px(p + 0.42 * disc)], 225)
        cv2.fillPoly(big, [to_px(p + 0.15 * disc)], 25)
    if blocker:
        cv2.fillPoly(big, [to_px(np.array([[-0.28, 1.50], [0.28, 1.50], [0.28, 1.85], [-0.28, 1.85]]))], 25)
    g = cv2.resize(big, (size, size), interpolation=cv2.INTER_AREA).astype(np.float32)
    g = cv2.GaussianBlur(g, (0, 0), 0.7)
    g += rng.normal(0, 2.0, g.shape)
    return np.clip(np.round(g), 0, 255).astype(np.uint8), c


def main():
    rng = np.random.default_rng(4)
    cases = []
    for k in range(60):
        shape = st.SHAPES[k % 5]
        yaw = float(rng.uniform(-math.pi, math.pi))
        r = float(rng.uniform(9, 30))
        size = int(4.4 * r) + 8
        g, c = render(shape, yaw, r, size, rng, int(rng.integers(0, 3)), bool(rng.random() < 0.25))
        fold = (st.FOLD[shape][0], yaw) if shape in st.FOLD else None
        vote = st.front_vote(g, c, r, 225.0 * 0.95 + 5, 30.0 + 5, fold, [])
        cases.append(dict(w=size, h=size, img=base64.b64encode(g.tobytes()).decode(), cx=float(c[0]), cy=float(c[1]),
                          r=r, white=225.0 * 0.95 + 5, black=35.0, fold=list(fold) if fold else None, yaw=yaw,
                          vote=[[float(s), float(b)] for s, b in vote] if vote else None,
                          margin=float(st.vote_margin(vote)) if vote else None, shape=shape))
    dst = os.path.join(HERE, "..", "app", "src", "test", "resources", "vote", "cases.json")
    json.dump(cases, open(dst, "w"))
    ok = sum(1 for cs in cases if cs["vote"] and abs((cs["vote"][0][1] - cs["yaw"] + math.pi) % (2 * math.pi) - math.pi) < 0.05)
    print(f"{len(cases)} cases, best direction right on {ok}; wrote {os.path.relpath(dst)}")


if __name__ == "__main__":
    main()
