#!/usr/bin/env python3
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "app", "src", "test", "resources", "calib")
sys.path.insert(0, HERE)
import calib_to_json

K = np.array([[1450.5, 0.0, 960.25], [0.0, 1449.75, 540.5], [0.0, 0.0, 1.0]])
D5 = np.array([[0.16, -0.58, 0.0002, -0.0004, 0.6]])
SETTINGS = json.dumps({"hello_config": {"camera_id": "0", "width": 1920, "height": 1080, "fps": 60},
                       "device": "motorola moto g57 power", "width": 1920, "height": 1080})
R_WC = np.array([[1.0, 0.0, 0.0], [0.0, -0.9998, -0.02], [0.0, 0.02, -0.9998]])
CAM = np.array([0.12, -0.05, 2.91])


def main():
    os.makedirs(OUT, exist_ok=True)
    p = lambda n: os.path.join(OUT, n)
    phone = dict(K=K, D=D5, model="standard", board_tag_cm=8.6, size=np.array([1920, 1080]), rms_fit=0.47,
                 rms_heldout=0.48, views=67, settings=SETTINGS, source="x_views.npz")
    np.savez(p("phone_calib.npz"), **phone)
    np.savez_compressed(p("phone_calib_compressed.npz"), **phone)
    np.savez(p("rational.npz"), K=K, D=np.arange(1, 9) * 0.01, model="rational", size=np.array([1920, 1080]))
    np.savez(p("fisheye.npz"), K=K, D=np.array([0.01, -0.02, 0.003, -0.004]), model="fisheye")
    np.savez(p("d455_style.npz"), K=K, D=D5.ravel(), image_size=np.array([1280, 800]), rms=0.3, model="pinhole",
             source="calib_views")
    np.savez(p("floor_pose.npz"), R_wc=R_WC, t_wc=-R_WC @ CAM, cam_pos=CAM,
             leveled_from=np.array(["a", "b", "c", "d", "e"], dtype="<U8"))
    np.savez(p("fortran.npz"), K=np.asfortranarray(K), D=D5)
    bad = K.copy()
    bad[0, 0] = 0.0
    np.savez(p("bad_k.npz"), K=bad, D=D5)
    np.savez(p("views_only.npz"), ids=np.array([[1, 2], [3]], dtype=object), size=np.array([1920, 1080]))
    with open(p("calib.json"), "w") as fh:
        json.dump(calib_to_json.convert(p("phone_calib.npz"), p("floor_pose.npz")), fh, indent=1)
    print("wrote", sorted(os.listdir(OUT)))


if __name__ == "__main__":
    main()
