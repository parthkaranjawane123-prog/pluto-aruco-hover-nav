"""
Minimal raw video recorder (no drone connection, no motors, no overlays).
Saves raw USB FPV frames to id1_raw.avi using MJPG at 20 fps.

Usage:
    python land_aruco_hover/record_raw.py --usb-device 1 --out id1_raw.avi --sec 15
"""

import argparse
import threading
import time

import cv2

import camera
import state


def main():
    ap = argparse.ArgumentParser(description="Record raw USB camera video with no overlays.")
    ap.add_argument("--usb-device", default="1")
    ap.add_argument("--out", default="id1_raw.avi")
    ap.add_argument("--fps", type=float, default=20.0)
    ap.add_argument("--sec", type=float, default=0.0, help="Auto-stop after N seconds (0 = Ctrl+C or q)")
    args = ap.parse_args()

    state.video_stop_event.clear()
    t = threading.Thread(target=camera.usb_video_loop, args=(args.usb_device,), daemon=True)
    t.start()

    out = None
    last_ver = -1
    frames = 0
    t_start = time.time()
    print(f"[INFO] Waiting for camera (usb-device={args.usb_device})...")

    try:
        while True:
            if args.sec > 0 and out is not None and (time.time() - t_start) >= args.sec:
                break
            with state.frame_lock:
                ver = state._frame_version["v"]
                frame = state.latest_frame.copy() if (state.latest_frame is not None and ver != last_ver) else None
            if frame is None:
                time.sleep(0.005)
                continue
            last_ver = ver

            if out is None:
                h, w = frame.shape[:2]
                out = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"MJPG"), args.fps, (w, h))
                t_start = time.time()
                print(f"[OK] Recording raw {w}x{h} @ {args.fps:.0f}fps to {args.out} (press q or Ctrl+C to stop)")

            out.write(frame.copy())
            frames += 1

            cv2.imshow("RAW Preview (no overlays saved)", frame)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        state.video_stop_event.set()
        if out is not None:
            out.release()
        cv2.destroyAllWindows()
        print(f"[DONE] Saved {frames} raw frames to {args.out}")


if __name__ == "__main__":
    main()
