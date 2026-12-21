"""
Dry-run waypoint navigation helper for 10 cm ArUco cards using card_id.py.
Motor output is DISABLED by default (DRY_RUN = True); prints intended commands only.

Usage (offline video test, zero motor commands):
    python land_aruco_hover/tiny_wp_nav.py <video.mp4> [max_frames]
"""

import math
import sys
import time

import cv2
import numpy as np

import card_id

# ---------------- Tunable Constants ----------------
DRY_RUN = True              # Keep True until props-off & video tests pass
TARGET_IDS = (0, 1, 2)      # Straight-line route: 0 -> 1 -> 2
CONFIRM_READS = 3           # Consecutive matching reads required to accept an ID
MAX_MATCH_DIST_PX = 25.0    # Max pixel jump between consecutive matching reads
LOST_TIMEOUT_SEC = 1.0      # Level out & alert if no confirmed marker for 1.0 s
HOLD_SEC = 15.0             # Dwell seconds inside BOX_PX before advancing
BOX_PX = 40.0               # Settled hover box half-width (px)
STEP_PITCH_CMD = 20         # Gentle forward pitch RC offset during SEARCH (~1 m step)
STEP_TIMEOUT_SEC = 3.5      # Max blind SEARCH duration before stopping & alerting
BLACK_MEAN_MAX = 5.0        # Frames darker & flatter than this count as black
BLACK_STD_MAX = 5.0
# ---------------------------------------------------


class MarkerConfirmer:
    """Track each marker separately; confirm after CONFIRM_READS consecutive matches."""

    def __init__(self, needed=CONFIRM_READS, max_dist_px=MAX_MATCH_DIST_PX):
        self.needed = int(needed)
        self.max_dist_px = float(max_dist_px)
        self._tracks = []  # [{"key": (mid, turns), "xy": (cx, cy), "count": int, "score": float}]

    def reset(self):
        self._tracks = []

    def update(self, detections):
        """
        detections: list of (cx, cy, w, h, marker_id, turns, score).
        Tracks every marker independently; drops any track not seen this frame.
        Returns list of confirmed (cx, cy, marker_id, turns, score).
        """
        if not detections:
            self.reset()
            return []

        used_tracks = set()
        new_tracks = []
        confirmed = []

        for cx, cy, _w, _h, mid, turns, score in detections:
            key = (mid, turns)
            best_idx = None
            best_dist = self.max_dist_px + 1.0
            for idx, tr in enumerate(self._tracks):
                if idx in used_tracks or tr["key"] != key:
                    continue
                dist = math.hypot(cx - tr["xy"][0], cy - tr["xy"][1])
                if dist <= self.max_dist_px and dist < best_dist:
                    best_dist = dist
                    best_idx = idx

            if best_idx is not None:
                used_tracks.add(best_idx)
                cnt = self._tracks[best_idx]["count"] + 1
            else:
                cnt = 1

            new_tracks.append({"key": key, "xy": (cx, cy), "count": cnt, "score": score})
            if cnt >= self.needed:
                confirmed.append((cx, cy, mid, turns, score))

        self._tracks = new_tracks
        confirmed.sort(key=lambda d: d[4], reverse=True)
        return confirmed


class TinyWaypointNav:
    """Dry-run 0 -> 1 -> 2 straight-line waypoint state machine."""

    def __init__(self, frame_w=640, frame_h=480, dry_run=DRY_RUN):
        self.frame_w = frame_w
        self.frame_h = frame_h
        self.dry_run = dry_run
        self.confirmer = MarkerConfirmer()
        self.wp_idx = 0
        self.mode = "HOLD"          # "HOLD", "SEARCH", "ALERT", "DONE"
        self.dwell_sec = 0.0
        self.last_t = None
        self.last_confirmed_t = None
        self.search_start_t = None
        self.alert_printed = False
        self._prev_gray = None
        self.black_frames = 0
        self.frozen_frames = 0

    def _emit_cmd(self, msg):
        prefix = "[DRY_RUN CMD]" if self.dry_run else "[CMD]"
        print(f"{prefix} {msg}")

    def _is_black_or_frozen(self, gray):
        if gray is None or gray.size == 0:
            self.black_frames += 1
            return "black"
        if float(gray.mean()) < BLACK_MEAN_MAX and float(gray.std()) < BLACK_STD_MAX:
            self.black_frames += 1
            return "black"
        if self._prev_gray is not None and gray.shape == self._prev_gray.shape and np.array_equal(gray, self._prev_gray):
            self.frozen_frames += 1
            return "frozen"
        self._prev_gray = gray.copy()
        return None

    def step(self, gray, now_t=None):
        if now_t is None:
            now_t = time.time()
        dt = 0.0 if self.last_t is None else max(0.0, min(0.25, now_t - self.last_t))
        self.last_t = now_t

        bad = self._is_black_or_frozen(gray)
        if bad is not None:
            # Count as a miss; never reuse an old position
            self.confirmer.update([])
            confirmed_list = []
        else:
            detections = []
            for cx, cy, w, h in card_id.find_cards(gray):
                res = card_id.read_id(gray, cx, cy, w, ids=TARGET_IDS)
                if res is not None:
                    mid, turns, score = res
                    detections.append((cx, cy, w, h, mid, turns, score))
            confirmed_list = self.confirmer.update(detections)

        target_id = TARGET_IDS[self.wp_idx]
        target_hit = next((c for c in confirmed_list if c[2] == target_id), None)

        # In SEARCH, only the NEXT target ID counts as confirmed arrival / resets timeout
        if self.mode == "SEARCH":
            if target_hit is not None:
                self.last_confirmed_t = now_t
                self.alert_printed = False
                self.mode = "HOLD"
                self.dwell_sec = 0.0
                self._emit_cmd(f"Found target ID {target_id} (s={target_hit[4]:.2f}) -- entering HOLD")
            else:
                elapsed = now_t - (self.search_start_t if self.search_start_t is not None else now_t)
                if elapsed >= STEP_TIMEOUT_SEC:
                    if not self.alert_printed:
                        self._emit_cmd(
                            f"[ALERT] SEARCH timeout ({STEP_TIMEOUT_SEC:.1f}s) for ID {target_id} -- "
                            "STOP forward commands, LEVEL OUT (1500/1500/1500) & take over or land!"
                        )
                        self.alert_printed = True
                    self.mode = "ALERT"
                else:
                    seen_other = [c[2] for c in confirmed_list]
                    note = f" [ignoring non-target ID(s) {seen_other}]" if seen_other else ""
                    self._emit_cmd(
                        f"SEARCH ID {target_id}: forward (rcPitch=1500+{STEP_PITCH_CMD}) "
                        f"{elapsed:.1f}/{STEP_TIMEOUT_SEC:.1f}s{note}"
                    )
                return confirmed_list

        if self.mode == "ALERT" or self.mode == "DONE":
            return confirmed_list

        # HOLD mode
        if target_hit is not None:
            self.last_confirmed_t = now_t
            self.alert_printed = False
            cx, cy, mid, turns, score = target_hit
            x_err = (self.frame_w / 2.0) - cx
            y_err = cy - (self.frame_h / 2.0)
            in_box = abs(x_err) <= BOX_PX and abs(y_err) <= BOX_PX
            if in_box:
                self.dwell_sec += dt
            self._emit_cmd(
                f"HOLD ID {mid} k={turns} err=({x_err:+.0f},{y_err:+.0f})px "
                f"dwell={self.dwell_sec:.1f}/{HOLD_SEC:.0f}s in_box={in_box}"
            )
            if self.dwell_sec >= HOLD_SEC:
                if self.wp_idx + 1 < len(TARGET_IDS):
                    self.wp_idx += 1
                    self.dwell_sec = 0.0
                    self.mode = "SEARCH"
                    self.search_start_t = now_t
                    self.alert_printed = False
                    self._emit_cmd(
                        f"HOLD complete -> SEARCH ID {TARGET_IDS[self.wp_idx]}: "
                        f"step forward (rcPitch=1500+{STEP_PITCH_CMD}, rcRoll=1500)"
                    )
                else:
                    self.mode = "DONE"
                    self._emit_cmd("Route 0 -> 1 -> 2 complete -> intended: LAND")
            return confirmed_list

        # No target confirmation this frame while in HOLD
        if self.last_confirmed_t is not None and (now_t - self.last_confirmed_t) >= LOST_TIMEOUT_SEC:
            if not self.alert_printed:
                self._emit_cmd(
                    f"[ALERT] No confirmed marker for >= {LOST_TIMEOUT_SEC:.1f}s -- "
                    "LEVEL OUT (rcRoll=1500, rcPitch=1500, rcYaw=1500)! Take over or land."
                )
                self.alert_printed = True
            self.mode = "ALERT"
        return confirmed_list


def test_video(video_path, max_frames=None):
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"Could not open video: {video_path}")
        return
    fps = cap.get(cv2.CAP_PROP_FPS) or 20.0
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    nav = TinyWaypointNav(frame_w=w, frame_h=h, dry_run=True)
    n = 0
    confirmed_counts = {}
    last_any_conf_t = None
    max_gap_s = 0.0
    while max_frames is None or n < max_frames:
        ok, frame = cap.read()
        if not ok:
            break
        now_t = n / fps
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        c_list = nav.step(g, now_t=now_t)
        if c_list:
            if last_any_conf_t is not None:
                max_gap_s = max(max_gap_s, now_t - last_any_conf_t)
            last_any_conf_t = now_t
            for c in c_list:
                key = (c[2], c[3])
                confirmed_counts[key] = confirmed_counts.get(key, 0) + 1
        n += 1
    if last_any_conf_t is not None and n > 0:
        max_gap_s = max(max_gap_s, (n - 1) / fps - last_any_conf_t)
    elif n > 0:
        max_gap_s = (n - 1) / fps
    cap.release()
    print(
        f"VIDEO SUMMARY: {video_path} | frames={n} fps={fps:.1f} | "
        f"black={nav.black_frames} frozen={nav.frozen_frames} | "
        f"confirmed(id,k)={confirmed_counts} | longest_gap={max_gap_s:.2f}s"
    )


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python land_aruco_hover/tiny_wp_nav.py <video.mp4> [max_frames]")
        sys.exit(1)
    mf = int(sys.argv[2]) if len(sys.argv) >= 3 else None
    test_video(sys.argv[1], max_frames=mf)
