"""
Minimal VL53L1X ToF Checker (no motors, no camera)
===================================================
Connects to the Pluto drone over Wi-Fi, enables Developer Mode, and prints
live downward VL53L1X readings + laser health status every 0.2 seconds.

Usage:
  python land_aruco_hover/check_tof.py
"""

import argparse
import time

from pluto_link import PlutoWithToF


def main():
    ap = argparse.ArgumentParser(description="Live VL53L1X ToF sensor checker (safe, no arming).")
    ap.add_argument("--cam", action="store_true", help="Use camera module Wi-Fi (192.168.0.1) instead of 192.168.4.1")
    args = ap.parse_args()

    pluto = PlutoWithToF()
    if args.cam:
        pluto.cam()

    print("[INFO] Connecting to Pluto...")
    pluto.connect()
    if not pluto.connected:
        print("[ERROR] Could not connect. Join the drone's Wi-Fi and retry.")
        return

    pluto.devOn()
    print("[OK] Connected (Developer Mode ON). Lift the drone by hand and press Ctrl+C to stop.\n")

    try:
        while True:
            tof_cm = pluto.get_tof_cm()
            tof_age = pluto.get_tof_age()
            down_state, alt_init_ok = pluto.get_laser_status()
            fc_alt = pluto.get_height()

            if tof_cm is None:
                tof_str = "   -- cm (no reading)"
            else:
                stale = " [STALE!]" if (tof_age is not None and tof_age > 0.4) else ""
                tof_str = f"{tof_cm:6.1f} cm ({int(round(tof_cm * 10)):4d} mm) age={tof_age:.2f}s{stale}"

            laser_str = f"{down_state or '--':8s} ALTINIT={'YES' if alt_init_ok else ('NO' if alt_init_ok is False else '--')}"
            print(f"TOF: {tof_str}  |  LASER: {laser_str}  |  FC_ALT: {fc_alt} cm")
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n[INFO] Stopping...")
    finally:
        try:
            pluto.disconnect()
        except Exception:
            pass
        print("[OK] Disconnected.")


if __name__ == "__main__":
    main()
