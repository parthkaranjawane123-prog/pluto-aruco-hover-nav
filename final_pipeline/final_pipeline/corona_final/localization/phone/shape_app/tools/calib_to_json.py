#!/usr/bin/env python3
"""Convert a camera calibration (.npz) to the calib.json file read by Shape Cam."""
import argparse
import json

import numpy as np


def convert(calib, floor=None):
    c = np.load(calib, allow_pickle=False)
    out = {"K": c["K"].astype(float).tolist(), "D": c["D"].astype(float).reshape(-1).tolist(),
           "model": str(c["model"]) if "model" in c.files else "fisheye"}
    for key in ("size", "image_size"):
        if key in c.files:
            out["size"] = [int(v) for v in np.asarray(c[key]).reshape(-1)[:2]]
    if "settings" in c.files:
        st = json.loads(str(c["settings"]))
        if st.get("device"):
            out["device"] = st["device"]
        fps = (st.get("hello_config") or {}).get("fps")
        if fps:
            out["fps"] = int(fps)
    if floor:
        f = np.load(floor, allow_pickle=False)
        out["R_wc"] = f["R_wc"].astype(float).tolist()
        out["cam_pos"] = f["cam_pos"].astype(float).reshape(3).tolist()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("calib")
    ap.add_argument("--floor")
    ap.add_argument("-o", "--out", default="calib.json")
    a = ap.parse_args()
    with open(a.out, "w") as fh:
        json.dump(convert(a.calib, a.floor), fh, indent=1)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
