"""
Flight logging and background annotated video recording.
"""

import atexit
import os
import queue
import threading
import time

import cv2

import state

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PHOTO_DIR = os.path.join(BASE_DIR, "captures")
LOG_DIR = os.path.join(BASE_DIR, "flight_logs")
os.makedirs(LOG_DIR, exist_ok=True)
os.makedirs(PHOTO_DIR, exist_ok=True)
_log_filename = os.path.join(LOG_DIR, f"flight_{time.strftime('%Y%m%d_%H%M%S')}.log")
_video_filename = _log_filename.replace(".log", ".mp4")
_log_lock = threading.Lock()
_video_writer_lock = threading.Lock()
_video_writer = None


def _close_video_writer():
    global _video_writer
    with _video_writer_lock:
        if _video_writer is not None:
            try:
                _video_writer.release()
            except Exception:
                pass
            _video_writer = None


atexit.register(_close_video_writer)


def log_event(category, message):
    timestamp = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"
    formatted_msg = f"[{timestamp}] [{category.upper()}] {message}"
    print(formatted_msg)
    with state._recent_logs_lock:
        state._recent_logs.append(formatted_msg)
        if len(state._recent_logs) > 80:
            del state._recent_logs[:-80]
    try:
        with _log_lock:
            with open(_log_filename, "a", encoding="utf-8") as f:
                f.write(formatted_msg + "\n")
    except Exception:
        pass


def _video_writer_loop(pluto):
    global _video_writer
    while not state.stop_event.is_set():
        try:
            rec = state._video_queue.get(timeout=0.2)
        except queue.Empty:
            continue
        with _video_writer_lock:
            if _video_writer is None:
                h, w = rec.shape[:2]
                _video_writer = cv2.VideoWriter(
                    _video_filename, cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (w, h)
                )
            if _video_writer is not None and _video_writer.isOpened():
                tof_now = pluto.get_tof_cm()
                with state.airborne_lock:
                    air_now = state.airborne_state["airborne"]
                with state._telemetry_lock:
                    xe = state._telemetry_snapshot["x_err_px"]
                    ye = state._telemetry_snapshot["y_err_px"]
                hud = f"{time.strftime('%H:%M:%S')} | {'AIR' if air_now else 'GND'} | tof={tof_now if tof_now is not None else '--'}cm | x={xe:+.0f} y={ye:+.0f}"
                cv2.putText(rec, hud, (8, rec.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
                _video_writer.write(rec)
