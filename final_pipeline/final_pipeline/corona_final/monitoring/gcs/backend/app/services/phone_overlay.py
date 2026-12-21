import json
import time
from pathlib import Path
import cv2
import numpy as np
from ..config import config, LOGS_DIR


def annotate(jpeg):
    try:
        packet = json.loads((LOGS_DIR / 'camera' / 'latest_poses.json').read_text())
        if time.time() - packet['received'] > .5:
            return jpeg
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return jpeg
        h, w = img.shape[:2]
        fleet = {d.get('tag_id'): d for d in config.drones}
        for m in packet.get('markers', []):
            if m.get('tag_conf', 0) < .8 or m.get('tag') not in fleet:
                continue
            px, py = m['px']
            u, v = int((1080 - py) * w / 1080), int(px * h / 1920)
            x, y, z = m['xyz']
            d = fleet[m['tag']]
            text = f"{d['name']} Tag {m['tag']}  x {x:.2f}  y {-y:.2f}  z {z:.2f} m"
            scale = max(.45, w / 1500)
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
            tx = max(4, min(u - tw // 2, w - tw - 8))
            ty = max(th + 10, min(v - int(m.get('r_px', 25) * w / 1080) - 15, h - 12))
            cv2.rectangle(img, (u-12, v-12), (u+12, v+12), (126,212,166), 2)
            cv2.rectangle(img, (tx-4, ty-th-6), (tx+tw+4, ty+6), (25,25,25), -1)
            cv2.putText(img, text, (tx,ty), cv2.FONT_HERSHEY_SIMPLEX, scale, (180,255,210), 2, cv2.LINE_AA)
        ok, encoded = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return encoded.tobytes() if ok else jpeg
    except (OSError, ValueError, KeyError, TypeError):
        return jpeg
