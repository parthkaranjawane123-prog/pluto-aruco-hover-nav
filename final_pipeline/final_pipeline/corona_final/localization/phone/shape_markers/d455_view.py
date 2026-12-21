import math
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

RAW_URL = "http://127.0.0.1:8765/raw"
VIEW_PORT = 8781
POLL_HZ = 30.0


class HttpRawCapture:

    def __init__(self, url):
        self.url, self.t_next = url, 0.0

    def read(self):
        dt = self.t_next - time.monotonic()
        if dt > 0:
            time.sleep(dt)
        self.t_next = time.monotonic() + 1.0 / POLL_HZ
        for _ in range(50):
            try:
                with urllib.request.urlopen(self.url, timeout=2.0) as r:
                    img = cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    return True, img
            except OSError:
                pass
            time.sleep(0.1)
        return False, None

    def set(self, *a):
        return False

    def get(self, prop):
        return POLL_HZ if prop == cv2.CAP_PROP_FPS else 0.0

    def release(self):
        pass


_real_capture = cv2.VideoCapture
cv2.VideoCapture = lambda src, *a: HttpRawCapture(src) if str(src).endswith("/raw") else _real_capture(src, *a)

latest = {"jpg": None, "n": 0}
cond = threading.Condition()


def imshow(_name, img):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if ok:
        with cond:
            latest["jpg"], latest["n"] = buf.tobytes(), latest["n"] + 1
            cond.notify_all()


cv2.imshow = imshow
cv2.waitKey = lambda *a: -1

PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>shape tracker - D455</title>
<style>body{margin:0;background:#111;color:#ddd;font:13px Inter,system-ui,sans-serif}
img{display:block;max-width:100vw;max-height:100vh;margin:auto}</style></head>
<body><img id="v"><script>
const v = document.getElementById("v");
function next() {
  const i = new Image();
  i.onload = () => { v.src = i.src; setTimeout(next, 0); };
  i.onerror = () => setTimeout(next, 500);
  i.src = "/frame?" + Date.now();
}
next();
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith("/frame"):
            with cond:
                seen = latest["n"]
                cond.wait_for(lambda: latest["n"] != seen, timeout=0.5)
                jpg = latest["jpg"]
            if jpg is None:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(jpg)
            except OSError:
                pass
        elif self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            seen = -1
            try:
                while True:
                    with cond:
                        cond.wait_for(lambda: latest["n"] != seen, timeout=2.0)
                        jpg, seen = latest["jpg"], latest["n"]
                    if jpg is None:
                        continue
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                    self.wfile.write(jpg + b"\r\n")
            except OSError:
                return
        else:
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(PAGE)


import shape_tracker as st

_draw = st.draw


def draw(vis, tracks, tracker, entries):
    _draw(vis, tracks, tracker, entries)
    y = 22
    cv2.rectangle(vis, (0, 0), (430, 16 + 20 * (len(entries) + 1)), (0, 0, 0), -1)
    cv2.putText(vis, "ID      x       y       z     yaw   conf", (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (200, 200, 200), 1, cv2.LINE_AA)
    for e in sorted(entries, key=lambda e: e["tag"]):
        y += 20
        yaw = f"{math.degrees(e['yaw']):+5.0f}" if "yaw" in e else "    -"
        tag = str(e["tag"]) if e["tag"] >= 0 else "?"
        col = (0, 255, 0) if e["tag_conf"] >= 0.8 else (0, 200, 255)
        txt = f"{tag:>2}  {e['xyz'][0]:+6.3f}  {e['xyz'][1]:+6.3f}  {e['xyz'][2]:5.3f}  {yaw}  {e['tag_conf']:.2f}"
        cv2.putText(vis, txt, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)


st.draw = draw

import csv, json, os

SESSION = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arena_logs",
                       time.strftime("session_%Y%m%d_%H%M%S"))
os.makedirs(SESSION)
log = {"k": -1, "t": 0.0, "t0": 0.0, "writer": None}
f_frames = open(os.path.join(SESSION, "frames.csv"), "w", newline="")
f_markers = open(os.path.join(SESSION, "markers.csv"), "w", newline="")
w_frames, w_markers = csv.writer(f_frames), csv.writer(f_markers)
w_frames.writerow(["frame", "t_unix", "n_markers", "ms"])
w_markers.writerow(["frame", "t_unix", "tag", "tag_conf", "track_id", "u_px", "v_px", "r_px",
                    "x_m", "y_m", "z_m", "yaw_deg", "yaw_conf"])

_step = st.ShapeTracker.step


def step(self, gray):
    log["k"] += 1
    log["t"], log["t0"] = time.time(), time.perf_counter()
    if log["writer"] is None:
        h, w = gray.shape[:2]
        log["writer"] = cv2.VideoWriter(os.path.join(SESSION, "frames.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                        POLL_HZ, (w, h), False)
    log["writer"].write(gray)
    return _step(self, gray)


_entries = st.marker_entries


def marker_entries(tracker, loc, tracks, r_m):
    out = _entries(tracker, loc, tracks, r_m)
    k, t = log["k"], log["t"]
    for e in out:
        yaw = round(math.degrees(e["yaw"]), 2) if "yaw" in e else ""
        w_markers.writerow([k, f"{t:.4f}", e["tag"], e["tag_conf"], e["id"], e["px"][0], e["px"][1], e["r_px"],
                            e["xyz"][0], e["xyz"][1], e["xyz"][2], yaw, e.get("yaw_conf", "")])
    w_frames.writerow([k, f"{t:.4f}", len(out), round((time.perf_counter() - log["t0"]) * 1e3, 2)])
    if k % 30 == 0:
        f_frames.flush()
        f_markers.flush()
    return out


st.ShapeTracker.step = step
st.marker_entries = marker_entries


def close_log(*_):
    if log["writer"] is not None:
        log["writer"].release()
    f_frames.close()
    f_markers.close()
    print(f"log closed: {SESSION}", flush=True)
    os._exit(0)

if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", VIEW_PORT), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"view on http://127.0.0.1:{VIEW_PORT}/", flush=True)
    print(f"logging to {SESSION}", flush=True)
    import signal
    signal.signal(signal.SIGTERM, close_log)
    signal.signal(signal.SIGINT, close_log)
    with open(os.path.join(SESSION, "meta.json"), "w") as f:
        json.dump({"argv": sys.argv[1:], "raw_url": RAW_URL, "start": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "camera": "D455 213522253470 via live_server /raw (JPEG q95)",
                   "note": "frames.mp4 is the tracker's grey input; replay: shape_tracker.py --src frames.mp4"},
                  f, indent=1)
    sys.argv = [sys.argv[0], "--src", RAW_URL, "--show"] + sys.argv[1:]
    st.main()
