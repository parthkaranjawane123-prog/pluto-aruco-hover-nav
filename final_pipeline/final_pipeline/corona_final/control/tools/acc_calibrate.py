#!/usr/bin/env python3
import argparse
import os
import socket
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from elq_msp import msp

MSP_ACC_CALIBRATION = 205
ap = argparse.ArgumentParser()
ap.add_argument('--ip', required=True)
ap.add_argument('--port', type=int, default=23)
a = ap.parse_args()
s = socket.create_connection((a.ip, a.port), timeout=3)
s.sendall(msp(MSP_ACC_CALIBRATION))
t = time.time(); got = b''
s.settimeout(0.5)
while time.time() - t < 3.0:
    try:
        got += s.recv(256)
    except socket.timeout:
        pass
s.shutdown(socket.SHUT_WR); time.sleep(0.5); s.close()
ok = b'$M>' in got
print(f'{a.ip}: calibration command sent; reply {"received" if ok else "NOT received"} ({len(got)} bytes). '
      'Keep the drone still for 3 s more.')
