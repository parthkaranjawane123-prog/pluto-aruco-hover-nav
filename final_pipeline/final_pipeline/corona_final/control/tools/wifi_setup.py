"""Configure the Wi-Fi module of a Pluto drone with +++AT commands over TCP port 23.

usage:
  python control/tools/wifi_setup.py [--host IP] [--port PORT] show
  python control/tools/wifi_setup.py station <ssid> <password>
  python control/tools/wifi_setup.py mode 1|2|3
  python control/tools/wifi_setup.py reset
  python control/tools/wifi_setup.py raw "<command>"
"""
import argparse
import socket
import sys
import time


def send(host, port, lines, wait=1.0):
    out = []
    with socket.create_connection((host, port), timeout=4) as s:
        s.settimeout(0.3)
        for line in lines:
            s.sendall((line + "\n").encode("ascii"))
            t_end, buf = time.monotonic() + wait, b""
            while time.monotonic() < t_end:
                try:
                    chunk = s.recv(1024)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
            text = buf.decode("ascii", errors="replace").strip()
            out.append((line, text))
            print(f"> {line}\n{text or '(no reply)'}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=23)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("show")
    st = sub.add_parser("station")
    st.add_argument("ssid")
    st.add_argument("password")
    md = sub.add_parser("mode")
    md.add_argument("mode", choices=["1", "2", "3"])
    sub.add_parser("reset")
    rw = sub.add_parser("raw")
    rw.add_argument("line")
    a = ap.parse_args()

    if a.cmd == "show":
        send(a.host, a.port, ["+++AT", "+++AT MODE", "+++AT STA", "+++AT SHOWIP"])
    elif a.cmd == "station":
        if " " in a.ssid or " " in a.password:
            sys.exit("SSID/password with spaces cannot be set with +++AT STA")
        send(a.host, a.port, ["+++AT", f"+++AT STA {a.ssid} {a.password}", "+++AT MODE 3", "+++AT STA"])
        print("\nNow reset the drone (power-cycle or `reset`), then find its IP on the router.")
    elif a.cmd == "mode":
        send(a.host, a.port, ["+++AT", f"+++AT MODE {a.mode}", "+++AT MODE"])
    elif a.cmd == "reset":
        send(a.host, a.port, ["+++AT RESET"], wait=0.5)
    else:
        send(a.host, a.port, [a.line])


if __name__ == "__main__":
    main()
