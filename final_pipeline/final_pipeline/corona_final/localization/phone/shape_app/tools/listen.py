#!/usr/bin/env python3
"""Receive Shape Cam UDP packets and print a summary once per second."""
import argparse
import json
import math
import socket
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--log", help="append every packet to this .jsonl file")
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", a.port))
    s.settimeout(1.0)
    log = open(a.log, "a") if a.log else None
    print(f"listening on UDP {a.port}")
    n, t_print, last, gaps, seq_last, lost = 0, time.time(), None, [], None, 0
    offset = None
    lat = []
    m_last, gaps_ms = None, []
    while True:
        try:
            b, addr = s.recvfrom(65536)
        except socket.timeout:
            b = None
        now = time.time()
        if b:
            pkt = json.loads(b)
            n += 1
            mono = time.monotonic()
            if "m_sent" in pkt and pkt.get("type") == "setpoints":
                if m_last is not None and pkt["seq"] == seq_last + 1:
                    gaps_ms.append(1000 * (pkt["m_sent"] - m_last))
                m_last = pkt["m_sent"]
            if "m_capture" in pkt:
                o = mono - pkt["m_capture"]
                offset = o if offset is None else min(offset, o)
                lat.append(o - offset)
            if seq_last is not None and pkt["seq"] > seq_last + 1:
                lost += pkt["seq"] - seq_last - 1
            seq_last = pkt["seq"]
            last = pkt
            if log:
                pkt["t_recv"] = now
                log.write(json.dumps(pkt) + "\n")
        if now - t_print >= 1.0:
            line = f"{n / (now - t_print):5.1f} pkt/s  lost {lost}"
            if lat:
                lat.sort()
                line += f"  delay spread p50 {1000 * lat[len(lat) // 2]:.1f} ms p95 {1000 * lat[int(0.95 * (len(lat) - 1))]:.1f} ms"
            if gaps_ms:
                gaps_ms.sort()
                line += (f"  interval p5 {gaps_ms[int(0.05 * (len(gaps_ms) - 1))]:.1f} p50 {gaps_ms[len(gaps_ms) // 2]:.1f}"
                         f" p95 {gaps_ms[int(0.95 * (len(gaps_ms) - 1))]:.1f} ms")
            if last and last.get("type") == "setpoints":
                line += f"  {last['formation']} {last['segment']} {last['tau']:.1f}/{last['t_end']:.1f} s"
                for t in last["targets"]:
                    x, y, z = t["xyz"]
                    line += f"  #{t['tag']}>{t['slot']} {x:+.3f},{y:+.3f},{z:.3f} vz {t['vel'][2]:+.2f} {math.degrees(t['yaw']):+.0f}d"
            elif last:
                for m in last["markers"]:
                    yaw = f" {math.degrees(m['yaw']):+4.0f}d" if "yaw" in m and m.get("yaw_conf", 0) >= 0.5 else ""
                    tr = "" if m["tag_conf"] >= 0.8 else "?"
                    x, y, z = m["xyz"]
                    line += f"  #{m['tag']}{tr} {x:+.3f},{y:+.3f},{z:.3f}{yaw}"
            print(line, flush=True)
            n, t_print, lat, lost, gaps_ms = 0, now, [], 0, []
            if log:
                log.flush()


if __name__ == "__main__":
    main()
