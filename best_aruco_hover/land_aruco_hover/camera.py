"""
Video capture loops (USB via ffmpeg and Pluto Wi-Fi camera module).
"""

import platform
import re
import shutil
import subprocess
import threading
import time

import numpy as np

try:
    import av
except ImportError:
    av = None

try:
    from plutocam import LWDrone
except ImportError:
    LWDrone = None

import config
import state
from logger import log_event

IS_WINDOWS = platform.system() == "Windows"


def _drain_ffmpeg_errors(stderr):
    suppress_prefixes = (
        "Input #0", "Metadata:", "Duration:", "Stream #0:",
        "Press [q]", "[mjpeg", "[swscaler", "deprecated pixel format",
        "av_interleaved_write_frame", "Error writing trailer",
    )
    for raw_line in stderr:
        line = raw_line.decode("utf-8", errors="ignore").strip()
        if not line or any(line.startswith(p) for p in suppress_prefixes):
            continue
        print(f"[FFMPEG] {line}")


def _list_dshow_video_devices():
    if not shutil.which("ffmpeg"):
        return []
    proc = subprocess.run(
        ["ffmpeg", "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
        capture_output=True, text=True,
    )
    devices = []
    in_video_section = False
    for line in proc.stderr.splitlines():
        if "DirectShow video devices" in line:
            in_video_section = True
            continue
        if "DirectShow audio devices" in line:
            in_video_section = False
            continue
        if "(video)" in line or (in_video_section and "Alternative name" not in line):
            m = re.search(r'"([^"]+)"', line)
            if m:
                devices.append(m.group(1))
    return devices


def _resolve_windows_device_name(device):
    if not str(device).isdigit():
        return str(device)
    devices = _list_dshow_video_devices()
    idx = int(device)
    if 0 <= idx < len(devices):
        return devices[idx]
    print(f"[WARN] USB device index {idx} not found. Available: {devices}")
    return str(device)


def usb_video_loop(device=None, width=config.USB_WIDTH, height=config.USB_HEIGHT, fps=config.USB_FPS):
    if device is None:
        device = config.USB_DEVICE
    if not shutil.which("ffmpeg"):
        print("[FATAL] ffmpeg not found in PATH.")
        state.stop_event.set()
        return

    if IS_WINDOWS:
        dev_name = _resolve_windows_device_name(device)
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-f", "dshow", "-video_size", f"{width}x{height}",
            "-framerate", str(fps), "-fflags", "nobuffer", "-flags", "low_delay",
            "-i", f"video={dev_name}",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "pipe:1",
        ]
    else:
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "warning",
            "-f", "avfoundation" if platform.system() == "Darwin" else "v4l2",
            "-framerate", str(fps), "-video_size", f"{width}x{height}",
            "-fflags", "nobuffer", "-flags", "low_delay",
            "-i", str(device), "-f", "rawvideo", "-pix_fmt", "bgr24", "pipe:1",
        ]

    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=width * height * 3 * 2)
    threading.Thread(target=_drain_ffmpeg_errors, args=(proc.stderr,), daemon=True).start()
    frame_bytes = width * height * 3

    try:
        while not state.stop_event.is_set() and not state.video_stop_event.is_set():
            raw = proc.stdout.read(frame_bytes)
            if len(raw) != frame_bytes:
                time.sleep(0.01)
                continue
            img = np.frombuffer(raw, dtype=np.uint8).reshape((height, width, 3)).copy()
            with state.frame_lock:
                state.latest_frame = img
                state._last_frame_time["t"] = time.time()
                state._frame_version["v"] += 1
    finally:
        proc.terminate()


def video_loop(cam):
    cam.start_video_stream()
    codec = av.CodecContext.create("h264", "r")
    try:
        while not state.stop_event.is_set() and not state.video_stop_event.is_set():
            try:
                packet = cam.recv_video_packet()
                if not packet:
                    continue
                frames = codec.decode(av.Packet(packet))
                if frames:
                    img = frames[-1].to_ndarray(format="bgr24")
                    with state.frame_lock:
                        state.latest_frame = img
                        state._last_frame_time["t"] = time.time()
                        state._frame_version["v"] += 1
            except Exception as exc:
                log_event("WARN", f"Video decode error: {exc}")
                time.sleep(0.02)
    finally:
        try:
            cam.stop_video_stream()
        except Exception:
            pass
