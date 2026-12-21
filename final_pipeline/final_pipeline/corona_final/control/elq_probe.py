#!/usr/bin/env python3
import argparse
import os
import socket
import statistics
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import elq_msp as proto


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ip', required=True)
    ap.add_argument('--port', type=int, default=23)
    ap.add_argument('--seconds', type=float, default=5.0)
    a = ap.parse_args()
    s = socket.create_connection((a.ip, a.port), timeout=3)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.settimeout(0.05)
    parser = proto.MspParser()
    clock = proto.ClockSync()
    sent, statuses, params, vbat = {}, [], {}, []
    rc = struct.pack('<8H', 1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000)
    for first in range(0, len(proto.PARAMS), 14):
        s.send(proto.msp(proto.MSP_ELQ_GETPAR, bytes([first])))
    t_end = time.time() + a.seconds
    nxt = 0.0
    while time.time() < t_end:
        if time.time() >= nxt:
            nxt = time.time() + 0.1
            s.send(proto.msp(proto.MSP_SET_RAW_RC, rc))
            t1 = int(time.time() * 1e6)
            s.send(proto.msp(proto.MSP_ELQ_STATUS))
            sent[t1] = t1
            s.send(proto.msp(110))
        try:
            b = s.recv(4096)
        except socket.timeout:
            continue
        t2 = int(time.time() * 1e6)
        for cmd, p in parser.feed(b):
            if cmd == proto.MSP_ELQ_STATUS and p:
                st = proto.decode_status(p)
                if st and sent:
                    clock.add(sent.pop(min(sent)), t2, st['t_fc'])
                    statuses.append((st, clock.rtt_min))
            elif cmd == proto.MSP_ELQ_STATUS and p is None:
                print('FAIL: the drone refuses MSP 227: it does not run the elq image')
                return 1
            elif cmd == proto.MSP_ELQ_GETPAR and p:
                first, n = p[0], p[1]
                for i in range(n):
                    params[first + i] = struct.unpack('<f', p[6 + 4 * i:10 + 4 * i])[0]
                params['crc'] = int.from_bytes(p[2:6], 'little')
            elif cmd == 110 and p and len(p) >= 2:
                vbat.append((p[0] | p[1] << 8) / 1000.0)
    t = time.time()
    while time.time() - t < 0.5:
        try:
            s.recv(4096)
        except socket.timeout:
            pass
    s.shutdown(socket.SHUT_WR)
    s.close()
    ok = True
    if not statuses:
        print('FAIL: no status reply (is it the elq image? is the link up?)')
        return 1
    st = statuses[-1][0]
    print(f'status: layout {st["layout"]}, state {st["state"]}, flags {proto.flag_names(st["flags"])}, fault {st["fault"]}, '
          f'{len(statuses)} replies in {a.seconds:.0f} s')
    n_par = len([k for k in params if isinstance(k, int)])
    vals = [params.get(i, float('nan')) for i in range(len(proto.PARAMS))]
    crc_local = proto.param_crc(vals) if n_par == len(proto.PARAMS) else None
    print(f'parameters: {n_par}/{len(proto.PARAMS)} read, drone crc {params.get("crc", 0):08x}, recomputed {crc_local or 0:08x}')
    ok &= n_par == len(proto.PARAMS) and crc_local == params.get('crc') == st['crc']
    for nm in ('xy_K_p', 'xy_K_v', 'z_K_p', 'z_K_v', 'm_type', 'blind_land_s', 'z_thr_max'):
        print(f'  {nm} = {params.get(proto.PIDX[nm], float("nan")):.4g}')
    rtts = [r for _, r in statuses if r]
    print(f'clock: round trip min {min(rtts) / 1000:.1f} ms (clean link ~5-10 ms; tens of ms = slow link state: power-cycle)'
          if rtts else 'clock: no round trip')
    if vbat:
        print(f'battery: {vbat[0]:.2f} V first, {min(vbat):.2f} V lowest, {vbat[-1]:.2f} V last')
    ok &= st['state'] == 'OFF' and st['layout'] == 1
    print('PROBE:', 'OK' if ok else 'CHECK THE LINES ABOVE')
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
