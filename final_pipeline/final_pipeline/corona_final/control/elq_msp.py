import math
import os
import re
import struct
import zlib

MSP_SET_RAW_RC = 200
MSP_ELQ_POSE, MSP_ELQ_STATUS, MSP_ELQ_SETPAR, MSP_ELQ_GETPAR = 226, 227, 229, 230
MSP_ELQ_DIAG = 231


def decode_diag(p):
    if not p or len(p) < 2:
        return 0, []
    n, lost, out = p[0], p[1], []
    for k in range(n):
        q = p[2 + 54 * k: 56 + 54 * k]
        if len(q) < 54:
            break
        (t, ix, iy, iz, sxy, sz, h, vz, thr, az, st, fl, iyaw, psi, wz, vib, ystk, cyc, eus,
         x, y, vx, vy, rl, pt, qsxy, qsz) = struct.unpack('<IhhhHHhhhhBBhhhhhHHhhhhhhHH', q)
        out.append(dict(t_fc=t, ix=ix / 1e4, iy=iy / 1e4, iz=iz / 1e4, sxy=sxy / 1e4, sz=sz / 1e4, h=h / 1e3, vz=vz / 1e3,
                        thr=thr, az=az / 100.0, state=st, gated_xy=fl & 1, gated_z=(fl >> 1) & 1, has_yaw=(fl >> 2) & 1,
                        iyaw=iyaw / 100.0, psi=psi / 100.0, wz=wz / 10.0, vib=vib / 1000.0, ystk=ystk, cycle_us=cyc, elq_us=eus,
                        x=x / 1e3, y=y / 1e3, vx=vx / 1e3, vy=vy / 1e3, roll=rl, pitch=pt, qs_xy=qsxy / 10.0, qs_z=qsz / 10.0))
    return lost, out

CMD = dict(none=0, takeoff=1, land=2, hold=3, start=4, kill=5, stream=6)
STATES = ['OFF', 'IDLE', 'RAMP', 'CLIMB', 'HOLD', 'MISSION', 'STREAM', 'LAND', 'LANDED', 'KILLED']
FLAGS = dict(active=0x1, pose_ok=0x2, clock_ok=0x4, baro=0x8, tof=0x10, rx_lost=0x20, blind=0x40, mis_ok=0x80,
             started=0x100, disarm_req=0x200, sat_z=0x400, sat_xy=0x800, gated=0x1000)
FAULTS = dict(fence=0x1, ceiling=0x2, blind=0x4, tilt=0x8, ramp=0x10, battery=0x20, stale=0x40)

PARAMS_H = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'firmware', 'src', 'elq_params.h')


def param_table(path=PARAMS_H):
    rows = []
    for line in open(path):
        m = re.match(r'\s*X\((\w+),\s*([-0-9.e]+)f?,\s*([-0-9.e]+)f?,\s*([-0-9.e]+)f?,\s*"(.*)"\)', line)
        if m:
            rows.append((m.group(1), float(m.group(2)), float(m.group(3)), float(m.group(4)), m.group(5)))
    return rows


PARAMS = param_table()
PIDX = {r[0]: i for i, r in enumerate(PARAMS)}


def msp(cmd, payload=b''):
    n = len(payload)
    c = n ^ cmd
    for b in payload:
        c ^= b
    return b'$M<' + bytes([n, cmd]) + payload + bytes([c & 0xff])


def u32(t_us):
    return int(t_us) & 0xffffffff


def pose_frame(seq, x, y, h, yaw_rad, t_cap_us, t_send_us, cmd=0, cmd_seq=0, enable=1, drone_id=0, t0_us=0,
               pose_valid=True, yaw_valid=True, sp=None, host_off=None):
    flags = (1 if pose_valid else 0) | (2 if yaw_valid else 0) | (4 if sp is not None else 0) | (8 if host_off is not None else 0)

    def mm(v):
        return max(-32768, min(32767, int(round(v * 1000))))
    yaw_cd = max(-32768, min(32767, int(round(math.degrees(math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))) * 100))))
    b = struct.pack('<BBhhhhIIBBBBI', flags, seq & 0xff, mm(x), mm(y), mm(h), yaw_cd, u32(t_cap_us), u32(t_send_us),
                    cmd & 0xff, cmd_seq & 0xff, 1 if enable else 0, drone_id & 0xff, u32(t0_us))
    b += struct.pack('<I', u32(host_off or 0))
    if sp is not None:
        p, v = sp
        b += struct.pack('<6h', *(mm(q) for q in list(p) + list(v)))
    return b


def setpar_frames(values):
    items = [((PIDX[k] if isinstance(k, str) else int(k)), float(v)) for k, v in values.items()]
    out = []
    for i in range(0, len(items), 12):
        chunk = items[i:i + 12]
        out.append(bytes([len(chunk)]) + b''.join(struct.pack('<Bf', k, v) for k, v in chunk))
    return out


def decode_status(p):
    if len(p) < 64:
        return None
    (layout, st, fl, fault, cseq, t_fc, x, y, h, vx, vy, vz, rx, ry, rh, bx, by, bz, hover, roll, pitch, thr, age, tau,
     poses, refused, clk, crc, t0, dclk) = struct.unpack('<BBHBBI3h3h3h3hh3hHhHHIIIh', p[:64])
    return dict(layout=layout, state=STATES[st] if st < len(STATES) else st, state_i=st, flags=fl, fault=fault,
                cmd_seq=cseq, t_fc=t_fc, est=(x / 1e3, y / 1e3, h / 1e3), vel=(vx / 1e3, vy / 1e3, vz / 1e3),
                ref=(rx / 1e3, ry / 1e3, rh / 1e3), bias=(bx / 1e3, by / 1e3, bz / 1e3), hover=hover,
                rc=(roll, pitch, thr), pose_age=age / 1e3, tau=tau / 100.0, poses=poses, refused=refused,
                clock_off=clk, crc=crc, t0_echo=t0, oneway_minus_used_ms=dclk / 10.0)


class ClockSync:

    def __init__(self, window=10.0):
        self.window = window
        self.samples = []
        self.off = None
        self.rtt_min = None
        self.skew_ppm = 0.0

    def add(self, t1_us, t2_us, t_fc_us):
        rtt = (t2_us - t1_us)
        if rtt < 0 or rtt > 2e6:
            return
        mid = (t1_us + t2_us) / 2.0
        off = (t_fc_us - mid) % 2 ** 32
        self.samples.append((t2_us, rtt, off))
        self.samples = [s for s in self.samples if t2_us - s[0] < self.window * 1e6]
        best = min(self.samples, key=lambda s: s[1])
        self.rtt_min = best[1]
        self.off = (best[2] + self.skew_ppm * 1e-6 * (t2_us - best[0])) % 2 ** 32
        if len(self.samples) > 40:
            h = len(self.samples) // 2
            a = min(self.samples[:h], key=lambda s: s[1])
            b = min(self.samples[h:], key=lambda s: s[1])
            dt = b[0] - a[0]
            if dt > 2e6:
                d = ((b[2] - a[2] + 2 ** 31) % 2 ** 32) - 2 ** 31
                self.skew_ppm = 0.8 * self.skew_ppm + 0.2 * (d / dt * 1e6)

    def offset(self):
        return None if self.off is None else int(self.off) & 0xffffffff


def flag_names(fl):
    return [k for k, v in FLAGS.items() if fl & v]


def param_crc(values_by_index):
    b = b''.join(struct.pack('<f', v) for v in values_by_index)
    return zlib.crc32(b) & 0xffffffff


class MspParser:

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b'$M')
            if i < 0:
                self.buf = self.buf[-1:] if self.buf[-1:] == b'$' else bytearray()
                return out
            if len(self.buf) - i < 5:
                del self.buf[:i]
                return out
            d, n, cmd = self.buf[i + 2], self.buf[i + 3], self.buf[i + 4]
            if len(self.buf) - i < 6 + n:
                del self.buf[:i]
                return out
            payload = bytes(self.buf[i + 5:i + 5 + n])
            c = n ^ cmd
            for b in payload:
                c ^= b
            ok = (c & 0xff) == self.buf[i + 5 + n]
            del self.buf[:i + 6 + n]
            if ok and d in (ord('>'), ord('!')):
                out.append((cmd, payload if d == ord('>') else None))
