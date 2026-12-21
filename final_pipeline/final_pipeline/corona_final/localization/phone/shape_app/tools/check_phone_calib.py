#!/usr/bin/env python3
"""Verify a Shape Cam phone calibration against an OpenCV solution computed on the laptop."""
import argparse
import json

import cv2
import numpy as np


def solve(obj, img, size):
    rms, K, D, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    return rms, K, D.ravel()


def heldout(obj, img, size, folds=5, seed=0):
    idx = np.random.default_rng(seed).permutation(len(img))
    errs = []
    for f in range(folds):
        test = idx[f::folds]
        train = [i for i in idx if i not in set(test)]
        _, K, D = solve([obj[i] for i in train], [img[i] for i in train], size)
        for i in test:
            ok, rv, tv = cv2.solvePnP(obj[i], img[i], K, D)
            p, _ = cv2.projectPoints(obj[i], rv, tv, K, D)
            errs.append(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - img[i].reshape(-1, 2)) ** 2, axis=1))))
    return float(np.median(errs)), float(np.percentile(errs, 90))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("views")
    a = ap.parse_args()
    j = json.load(open(a.views))
    cols, rows = j["pattern"]
    size = tuple(j["size"])
    o = np.zeros((cols * rows, 3), np.float32)
    o[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * j["square_m"]
    img = [np.array(v, np.float32).reshape(-1, 1, 2) for v in j["views"]]
    obj = [o] * len(img)
    rms, K, D = solve(obj, img, size)
    Kp, Dp = np.array(j["K"]).reshape(3, 3), np.array(j["D"])
    print(f"{len(img)} views, {size[0]}x{size[1]}, {j.get('fps')} fps, {j.get('device')}")
    print(f"error   phone {j['rms']:.3f} px   laptop {rms:.3f} px")
    for name, i in (("fx", (0, 0)), ("fy", (1, 1)), ("cx", (0, 2)), ("cy", (1, 2))):
        print(f"{name}  phone {Kp[i]:9.2f}   laptop {K[i]:9.2f}   diff {Kp[i] - K[i]:+.3f}")
    print("D   phone ", np.round(Dp, 5), "\n    laptop", np.round(D, 5))
    g = np.stack(np.meshgrid(np.linspace(0, size[0] - 1, 9), np.linspace(0, size[1] - 1, 6)), -1).reshape(-1, 1, 2)
    a1 = cv2.undistortPoints(g.astype(np.float64), Kp, Dp, P=K)
    a2 = cv2.undistortPoints(g.astype(np.float64), K, D, P=K)
    print(f"same pixel, phone vs laptop model: max {np.abs(a1 - a2).max():.3f} px apart")
    med, p90 = heldout(obj, img, size)
    print(f"held-out error (views not fitted): median {med:.3f} px, p90 {p90:.3f} px")


if __name__ == "__main__":
    main()
