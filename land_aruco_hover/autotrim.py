"""
Offline log-based auto-trim tool for Pluto Downward ArUco Hover.
Usage:
  python autotrim.py [logfile] [--apply] [--undo]
"""

import argparse
import glob
import json
import os
import re
import statistics
import sys
import time

import config

MIN_TOTAL_SEC = 15
SKIP_AFTER_ACQ_SEC = 2.0
MIN_STRETCH_SEC = 1.5
STEP_GAIN = 0.08
MAX_STEP = 4
MAX_STD_PX = 45
MAX_SIGN_CHANGES_PER_SEC = 1.5

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(BASE_DIR, "flight_logs")
TRIM_STATE_PATH = os.path.join(BASE_DIR, "trim_state.json")
TRIM_HISTORY_PATH = os.path.join(BASE_DIR, "trim_history.json")

TS_RE = re.compile(r"^\[(\d{2}):(\d{2}):(\d{2})\.(\d{3})\]\s+\[([A-Z]+)\]\s+(.*)$")
CTRL_RE = re.compile(r"x_err=([+-]?\d+)px\(R=[+-]?\d+\)\s+y_err=([+-]?\d+)px\(P=[+-]?\d+\).*?\bair=(True|False)\b")


def _parse_ts_sec(hh, mm, ss, ms):
    return int(hh) * 3600 + int(mm) * 60 + int(ss) + int(ms) / 1000.0


def _newest_log():
    files = sorted(glob.glob(os.path.join(LOG_DIR, "flight_*.log")))
    if not files:
        return None
    return max(files, key=os.path.getmtime)


def _load_current_trims():
    roll_trim = config.ROLL_TRIM
    pitch_trim = config.PITCH_TRIM
    if os.path.exists(TRIM_STATE_PATH):
        try:
            with open(TRIM_STATE_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)
            if "roll_trim" in data:
                roll_trim = int(data["roll_trim"])
            if "pitch_trim" in data:
                pitch_trim = int(data["pitch_trim"])
        except Exception:
            pass
    return roll_trim, pitch_trim


def _clamp_trim(val):
    return max(-config.AUTOTRIM_MAX_ABS, min(config.AUTOTRIM_MAX_ABS, int(val)))


def _undo_trim():
    if not os.path.exists(TRIM_HISTORY_PATH):
        print("[ERROR] No trim_history.json found; nothing to undo.")
        return 1
    with open(TRIM_HISTORY_PATH, "r", encoding="utf-8") as f:
        history = json.load(f)
    if not history:
        print("[ERROR] trim_history.json is empty; nothing to undo.")
        return 1
    last = history.pop()
    old = last["old"]
    restored = {
        "roll_trim": _clamp_trim(old["roll_trim"]),
        "pitch_trim": _clamp_trim(old["pitch_trim"]),
    }
    with open(TRIM_STATE_PATH, "w", encoding="utf-8") as f:
        json.dump(restored, f, indent=2)
    with open(TRIM_HISTORY_PATH, "w", encoding="utf-8") as f:
        json.dump(history, f, indent=2)
    print(f"[UNDO] Restored trim_state.json -> roll_trim={restored['roll_trim']}, pitch_trim={restored['pitch_trim']}")
    print("Note: Changes only take effect after restarting main.py / web_app.py.")
    return 0


def _analyze_log(log_path):
    stretches = []
    acq_start = None
    last_t = None
    ctrl_samples = []

    with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = TS_RE.match(line.strip())
            if not m:
                continue
            t = _parse_ts_sec(m.group(1), m.group(2), m.group(3), m.group(4))
            if last_t is not None and t < last_t - 43200:
                t += 86400.0
            last_t = t
            cat = m.group(5)
            msg = m.group(6)

            if cat == "VIS":
                if "acquired" in msg and acq_start is None:
                    acq_start = t
                elif "lost" in msg and acq_start is not None:
                    stretches.append((acq_start, t))
                    acq_start = None
            elif cat == "CTRL":
                mc = CTRL_RE.search(msg)
                if mc and mc.group(3) == "True":
                    ctrl_samples.append((t, int(mc.group(1)), int(mc.group(2))))

    if acq_start is not None and last_t is not None:
        stretches.append((acq_start, last_t))

    kept_stretches = [(s, e) for (s, e) in stretches if (e - s) >= MIN_STRETCH_SEC]
    usable_windows = []
    total_usable_sec = 0.0
    for s, e in kept_stretches:
        w_start = s + SKIP_AFTER_ACQ_SEC
        if e > w_start:
            usable_windows.append((w_start, e))
            total_usable_sec += (e - w_start)

    roll_vals = []
    pitch_vals = []
    roll_seq = []
    pitch_seq = []
    for w_idx, (ws, we) in enumerate(usable_windows):
        for t, x_err, y_err in ctrl_samples:
            if ws <= t <= we:
                roll_vals.append(x_err)
                pitch_vals.append(y_err)
                roll_seq.append((w_idx, x_err))
                pitch_seq.append((w_idx, y_err))

    return total_usable_sec, roll_vals, pitch_vals, roll_seq, pitch_seq


def _sign_changes_per_sec(seq, total_sec):
    if total_sec <= 0.0 or len(seq) < 2:
        return 0.0
    changes = 0
    prev_w = None
    prev_sign = 0
    for w_idx, val in seq:
        if w_idx != prev_w:
            prev_w = w_idx
            prev_sign = 1 if val > 0 else (-1 if val < 0 else 0)
            continue
        sign = 1 if val > 0 else (-1 if val < 0 else 0)
        if sign != 0:
            if prev_sign != 0 and sign != prev_sign:
                changes += 1
            prev_sign = sign
    return changes / total_sec


def _decide_axis(axis_name, vals, seq, total_sec, deadzone, current_trim):
    if total_sec < MIN_TOTAL_SEC or not vals:
        return {
            "axis": axis_name, "samples": len(vals), "median": 0.0, "std": 0.0,
            "sign_rate": 0.0, "current": current_trim, "proposed": current_trim,
            "decision": "SKIP (not enough clean hover)",
        }

    med = float(statistics.median(vals))
    std = float(statistics.pstdev(vals)) if len(vals) > 1 else 0.0
    sign_rate = _sign_changes_per_sec(seq, total_sec)

    if std > MAX_STD_PX or sign_rate > MAX_SIGN_CHANGES_PER_SEC:
        return {
            "axis": axis_name, "samples": len(vals), "median": med, "std": std,
            "sign_rate": sign_rate, "current": current_trim, "proposed": current_trim,
            "decision": "SKIP (oscillation, tune gains, not trim)",
        }

    if abs(med) <= deadzone:
        return {
            "axis": axis_name, "samples": len(vals), "median": med, "std": std,
            "sign_rate": sign_rate, "current": current_trim, "proposed": current_trim,
            "decision": "NO CHANGE (within deadzone)",
        }

    raw_delta = -STEP_GAIN * med
    delta = int(round(max(-MAX_STEP, min(MAX_STEP, raw_delta))))
    proposed = _clamp_trim(current_trim + delta)
    return {
        "axis": axis_name, "samples": len(vals), "median": med, "std": std,
        "sign_rate": sign_rate, "current": current_trim, "proposed": proposed,
        "decision": f"UPDATE ({delta:+d})",
    }


def main():
    ap = argparse.ArgumentParser(description="Offline auto-trim from flight logs.")
    ap.add_argument("logfile", nargs="?", default=None, help="Path to flight_*.log (default: newest in flight_logs/)")
    ap.add_argument("--apply", action="store_true", help="Write proposed trims to trim_state.json")
    ap.add_argument("--undo", action="store_true", help="Restore previous trims from trim_history.json")
    args = ap.parse_args()

    if args.undo:
        sys.exit(_undo_trim())

    log_path = args.logfile or _newest_log()
    if not log_path or not os.path.exists(log_path):
        print("[ERROR] No flight log found.")
        sys.exit(1)

    total_sec, roll_vals, pitch_vals, roll_seq, pitch_seq = _analyze_log(log_path)
    cur_roll, cur_pitch = _load_current_trims()

    r_res = _decide_axis("roll", roll_vals, roll_seq, total_sec, config.ROLL_DEADZONE_PX, cur_roll)
    p_res = _decide_axis("pitch", pitch_vals, pitch_seq, total_sec, config.PITCH_DEADZONE_PX, cur_pitch)

    print(f"Log: {log_path} | Usable hover time: {total_sec:.1f}s")
    print(f"{'axis':<6} | {'samples':>7} | {'median err':>10} | {'std':>6} | {'sign chg/s':>10} | {'current':>7} | {'proposed':>8} | decision")
    print("-" * 100)
    for res in (r_res, p_res):
        print(
            f"{res['axis']:<6} | {res['samples']:>7d} | {res['median']:>+10.1f} | "
            f"{res['std']:>6.1f} | {res['sign_rate']:>10.2f} | {res['current']:>+7d} | "
            f"{res['proposed']:>+8d} | {res['decision']}"
        )

    if args.apply:
        new_state = {"roll_trim": r_res["proposed"], "pitch_trim": p_res["proposed"]}
        with open(TRIM_STATE_PATH, "w", encoding="utf-8") as f:
            json.dump(new_state, f, indent=2)

        history = []
        if os.path.exists(TRIM_HISTORY_PATH):
            try:
                with open(TRIM_HISTORY_PATH, "r", encoding="utf-8") as f:
                    history = json.load(f)
            except Exception:
                history = []
        history.append({
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "logfile": os.path.basename(log_path),
            "old": {"roll_trim": cur_roll, "pitch_trim": cur_pitch},
            "new": new_state,
            "median_errors": {"roll_px": round(r_res["median"], 2), "pitch_px": round(p_res["median"], 2)},
        })
        with open(TRIM_HISTORY_PATH, "w", encoding="utf-8") as f:
            json.dump(history, f, indent=2)
        print(f"\n[APPLIED] Saved {TRIM_STATE_PATH} and appended to {TRIM_HISTORY_PATH}.")
    else:
        print("\n[DRY RUN] No files modified. Re-run with --apply to save.")

    print("Reminder: changes only take effect after restarting main.py / web_app.py.")


if __name__ == "__main__":
    main()
