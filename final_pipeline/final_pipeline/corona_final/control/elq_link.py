#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import select
import socket
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import elq_msp as proto

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from std_msgs.msg import Float64, String

TCP_NOTSENT_LOWAT = 25
MSP_ANALOG = 110
MSP_STATUS_STOCK = 101
FSI_NAMES = [(0, 'accel/gyro calibrating'), (1, 'mag calibrating'), (2, 'crash'), (3, 'low battery'), (4, 'low battery in flight'),
             (5, 'signal loss'), (6, 'not ok to arm: not level or not calibrated'), (7, 'ok to arm'), (8, 'armed')]
MSP_RAW_IMU, MSP_MOTOR, MSP_ATTITUDE = 102, 104, 108


def now_us():
    return int(time.time() * 1e6)


class ElqLink(Node):
    def __init__(self, cfg, params, log_dir, pose_hz=30.0, stat_hz=5.0, raw=False, pose_avg=False, diag_hz=10.0, fc_hz=10.0, bundle=False, arm_hz=0.0, att_always=False):
        name = cfg['drone']['name']
        super().__init__(f'elq_link_{name}')
        self.n, self.cfg = name, cfg
        d = cfg['drone']
        self.drone_id = int(cfg.get('elq', {}).get('drone_id', d.get('id', 0)) or 0)
        self.addr = (d['ip'], int(d.get('port', 23)))
        if cfg.get('link', {}).get('proxy_port'):
            self.addr = ('127.0.0.1', int(cfg['link']['proxy_port']))
        self.params = params
        self.sock = None
        self.parser = proto.MspParser()
        self.clock = proto.ClockSync()
        self.stat_sent = {}
        self.status = None
        self.seq = 0
        self.cmd, self.cmd_seq, self.t0_host = 0, 0, 0
        self.armed_req, self.enable_req = False, False
        self.floor = None
        self.floor_z = []
        self.yaw_deg, self.yaw_t = None, 0.0
        self.yaw_ref = None
        self.yaw_const = abs(float(params.get('yaw_k', 1.0))) < 1e-9
        self.yaw_seen, self.yaw_n_same, self.yaw_warned = None, 0, False
        self.dropped = 0
        self.sent = 0
        self.vbat = []
        self.params_ok = False
        self.t_last_rx = time.time()
        self.pose_hz, self.t_pose_sent = float(pose_hz), 0.0
        self.pose_avg, self.pose_acc = bool(pose_avg), []
        self.diag_div = int(round(10.0 / diag_hz)) if diag_hz > 0 else 0
        self.fc_div = int(round(10.0 / fc_hz)) if fc_hz > 0 else 0
        self.fc_set = (MSP_ATTITUDE, MSP_MOTOR) if 0 < fc_hz < 10 else (MSP_ATTITUDE, MSP_RAW_IMU, MSP_MOTOR)
        self.stat_div, self.tick_n = max(1, int(round(10.0 / float(stat_hz)))), 0
        os.makedirs(log_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.csv = open(os.path.join(log_dir, f'{stamp}_{name}_elq.csv'), 'w', newline='')
        self.w = csv.writer(self.csv)
        self.w.writerow(['t', 'state', 'flags', 'fault', 'x', 'y', 'h', 'vx', 'vy', 'vz', 'rx', 'ry', 'rh', 'bx', 'by', 'bz',
                         'hover', 'roll', 'pitch', 'thr', 'pose_age', 'tau', 'poses', 'refused', 'rtt_ms', 'clk_off',
                         'oneway_minus_used_ms', 't0_echo', 'vbat', 'dropped', 't_fc_s', 'cam_yaw_rel_deg'])
        self.fcw = csv.writer(open(os.path.join(log_dir, f'{stamp}_{name}_fc.csv'), 'w', newline='', buffering=1))
        self.fcw.writerow(['t', 'msg', 'v0', 'v1', 'v2', 'v3', 'v4', 'v5', 'v6', 'v7', 'v8', 'cam_yaw_rel_deg'])
        self.dgw = csv.writer(open(os.path.join(log_dir, f'{stamp}_{name}_diag.csv'), 'w', newline='', buffering=1))
        self.dgw.writerow(['t_host', 't_fc_cap_s', 'state', 'ix', 'iy', 'iz', 'sxy', 'sz', 'h', 'vz', 'thr', 'az', 'gated_xy', 'gated_z', 'has_yaw', 'lost',
                           'iyaw_deg', 'psi_deg', 'wz_dps', 'vib', 'yaw_stick', 'cycle_us', 'elq_us', 'x', 'y', 'vx', 'vy', 'roll', 'pitch', 'qs_xy', 'qs_z'])
        ns = f'/{name}'
        self.create_subscription(PoseArray, f'{ns}/whycon/raw' if raw else f'{ns}/whycon/poses', self.on_pose, 20)
        self.create_subscription(Float64, f'{ns}/tag/yaw_raw' if raw else f'{ns}/tag/yaw', self.on_yaw, 20)
        self.create_subscription(String, f'{ns}/elq/cmd', self.on_cmd, 10)
        self.create_subscription(String, '/swarm/elq/cmd', self.on_cmd, 10)
        self.create_subscription(String, f'{ns}/elq/params', self.on_params, 10)
        self.sp_rx = None
        self.create_subscription(String, f'{ns}/elq/setpoint', self.on_setpoint, 20)
        self.pub = self.create_publisher(String, f'{ns}/elq/status', 10)
        self.arm_div = int(round(10.0 / arm_hz)) if arm_hz > 0 else 0
        self.fc_armed, self.arm_req_t, self.arm_warned = None, None, 0.0
        self.att_always = att_always
        self.bundle = bundle
        self.pend, self.pend_t = b'', 0.0
        self.pend_stat = 0
        if bundle:
            self.create_timer(0.02, self.flush_pend)
        self.create_timer(0.1, self.tick_10hz)
        self.create_timer(1.0, self.tick_1hz)
        self.connect()

    def connect(self):
        s = socket.create_connection(self.addr, timeout=3.0)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            s.setsockopt(socket.IPPROTO_TCP, TCP_NOTSENT_LOWAT, 256)
        except OSError:
            pass
        s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        s.setblocking(False)
        self.sock = s
        self.get_logger().info(f'{self.n}: connected to {self.addr}')

    def send(self, frame, must=False):
        if self.sock is None:
            return False
        try:
            _, w, _ = select.select([], [self.sock], [], 0.05 if must else 0.0)
            if not w:
                self.dropped += 1
                return False
            self.sock.send(frame)
            self.sent += 1
            return True
        except (BlockingIOError, InterruptedError):
            self.dropped += 1
            return False
        except OSError:
            self.dropped += 1
            return False

    def queue(self, frame, stat=False):
        if not self.bundle:
            return self.send(frame)
        if not self.pend:
            self.pend_t = time.time()
        self.pend += frame
        self.pend_stat += 1 if stat else 0
        return True

    def send_pend(self, extra=b''):
        b, n = self.pend, self.pend_stat
        t1 = now_us()
        ok = self.send(b + extra) if (b or extra) else True
        if ok:
            self.pend, self.pend_stat = b'', 0
            for i in range(n):
                self.stat_sent[t1 + i] = t1 + i
            while len(self.stat_sent) > 20:
                self.stat_sent.pop(min(self.stat_sent))
        return ok

    def flush_pend(self):
        if self.pend and time.time() - self.pend_t > 0.06:
            self.send_pend()

    def read(self):
        if self.sock is None:
            return
        try:
            while True:
                b = self.sock.recv(4096)
                if not b:
                    break
                self.t_last_rx = time.time()
                for cmd, p in self.parser.feed(b):
                    self.on_reply(cmd, p)
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as e:
            self.get_logger().warn(f'{self.n}: socket error {e}')

    def on_reply(self, cmd, p):
        t2 = now_us()
        if cmd == proto.MSP_ELQ_STATUS and p:
            st = proto.decode_status(p)
            if st is None:
                return
            if self.stat_sent:
                t1 = self.stat_sent.pop(min(self.stat_sent))
                self.clock.add(t1, t2, st['t_fc'])
            self.status = st
            self.on_status(st)
        elif cmd == MSP_STATUS_STOCK and p and len(p) >= 10:
            import struct
            fsi, i2c, sens, boxes = struct.unpack('<HHHI', p[:10])
            armed = boxes & 1
            why = [nm for b, nm in FSI_NAMES if fsi >> b & 1 and nm not in ('armed', 'ok to arm')]
            self.fcw.writerow([f'{time.time():.3f}', 'arm', armed, fsi, sens, i2c, '|'.join(why), '', '', '', '', 'nan'])
            if armed != self.fc_armed:
                self.get_logger().info(f'{self.n}: flight controller {"ARMED" if armed else "not armed"}' + (f' ({", ".join(why)})' if why else ''))
            self.fc_armed = armed
            if self.armed_req and not armed and self.arm_req_t and time.time() - self.arm_req_t > 1.0 and time.time() - self.arm_warned > 2.0:
                self.arm_warned = time.time()
                self.get_logger().warn(f'{self.n}: arm requested {time.time() - self.arm_req_t:.1f} s ago, flight controller NOT armed: '
                                       + (', '.join(why) if why else 'no status flag set (arm block after a failsafe landing? power-cycle)'))
        elif cmd in (MSP_RAW_IMU, MSP_MOTOR, MSP_ATTITUDE) and p:
            import struct
            if cmd == MSP_RAW_IMU and len(p) >= 18:
                v, nm = struct.unpack('<9h', p[:18]), 'imu'
            elif cmd == MSP_MOTOR and len(p) >= 8:
                v, nm = struct.unpack('<4H', p[:8]), 'motor'
            elif cmd == MSP_ATTITUDE and len(p) >= 6:
                v, nm = struct.unpack('<3h', p[:6]), 'att'
            else:
                return
            cy = ((self.yaw_deg - self.yaw_ref + 180.0) % 360.0 - 180.0) if (self.yaw_deg is not None and self.yaw_ref is not None) else float('nan')
            ca = f'{self.yaw_deg:.2f}' if (nm == 'att' and self.yaw_deg is not None and time.time() - self.yaw_t < 0.5) else ''
            self.fcw.writerow([f'{time.time():.3f}', nm, *v, ca, *([''] * (8 - len(v))), f'{cy:.2f}'])
        elif cmd == proto.MSP_ELQ_DIAG and p:
            lost, recs = proto.decode_diag(p)
            for d in recs:
                self.dgw.writerow([f'{time.time():.3f}', f"{d['t_fc'] / 1e6:.4f}", d['state'], f"{d['ix']:.4f}", f"{d['iy']:.4f}",
                                   f"{d['iz']:.4f}", f"{d['sxy']:.4f}", f"{d['sz']:.4f}", f"{d['h']:.3f}", f"{d['vz']:.3f}", d['thr'],
                                   f"{d['az']:.2f}", d['gated_xy'], d['gated_z'], d['has_yaw'], lost,
                                   f"{d['iyaw']:.2f}", f"{d['psi']:.2f}", f"{d['wz']:.1f}", f"{d['vib']:.3f}", d['ystk'], d['cycle_us'], d['elq_us'],
                                   f"{d['x']:.4f}", f"{d['y']:.4f}", f"{d['vx']:.4f}", f"{d['vy']:.4f}", d['roll'], d['pitch'], d['qs_xy'], d['qs_z']])
                lost = 0
        elif cmd == MSP_ANALOG and p and len(p) >= 2:
            self.vbat.append((p[0] | (p[1] << 8)) / 1000.0)
        elif cmd == proto.MSP_ELQ_GETPAR and p:
            self.check_params(p)
        elif cmd == proto.MSP_ELQ_SETPAR and p is None:
            self.get_logger().error(f'{self.n}: parameters REFUSED by the drone (flying, or out of range)')

    def on_yaw(self, m):
        self.yaw_deg, self.yaw_t = float(m.data), time.time()
        self.yaw_n_same = self.yaw_n_same + 1 if self.yaw_deg == self.yaw_seen else 0
        self.yaw_seen = self.yaw_deg
        if self.yaw_n_same == 100 and not self.yaw_const and not self.yaw_warned:
            self.yaw_warned = True
            self.get_logger().warn(f'{self.n}: camera heading is constant ({self.yaw_deg:.1f} deg) but yaw_k > 0: no yaw '
                                   'compensation. Start the links with --cam-yaw-const (scripts: same YAW as the bridge) '
                                   'or the bridge with the camera heading.')

    def on_pose(self, m):
        if not m.poses:
            return
        p = m.poses[0].position
        st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        now = time.time()
        t_cap = st if 0.0 <= now - st < 0.5 else now
        st_name = self.status['state'] if self.status else 'OFF'
        if st_name in ('OFF', 'IDLE') and not self.armed_req:
            self.floor_z.append(p.z)
            self.floor_z = self.floor_z[-60:]
            self.floor = float(np.median(self.floor_z))
        if self.floor is None:
            return
        x, y, h = p.x / 10.0, p.y / 10.0, (self.floor - p.z) / 10.0
        if self.pose_avg:
            self.pose_acc.append((x, y, h, t_cap))
            self.pose_acc = self.pose_acc[-8:]
        if now - self.t_pose_sent < 1.0 / self.pose_hz - 0.004:
            return
        self.t_pose_sent = now
        if self.pose_avg and self.pose_acc:
            a = np.array(self.pose_acc); self.pose_acc = []
            x, y, h, t_cap = float(a[:, 0].mean()), float(a[:, 1].mean()), float(a[:, 2].mean()), float(a[:, 3].mean())
            self.n_avg = getattr(self, 'n_avg', 0) + len(a); self.n_sent = getattr(self, 'n_sent', 0) + 1
        yaw_ok = self.yaw_deg is not None and now - self.yaw_t < 0.5
        if yaw_ok and self.yaw_ref is None and self.armed_req:
            self.yaw_ref = self.yaw_deg
        yaw = math.radians((self.yaw_deg - (self.yaw_ref or 0.0) + 180.0) % 360.0 - 180.0) if yaw_ok else 0.0
        fr = proto.pose_frame(self.seq, x, y, h, yaw, int(t_cap * 1e6), now_us(), cmd=self.cmd, cmd_seq=self.cmd_seq,
                              enable=self.enable_req, drone_id=self.drone_id, t0_us=self.t0_host,
                              yaw_valid=yaw_ok and self.yaw_ref is not None, host_off=self.clock.offset(),
                              sp=self.setpoint_now(time.time()))
        self.seq += 1
        if self.bundle:
            self.send_pend(proto.msp(proto.MSP_ELQ_POSE, fr))
        else:
            self.send(proto.msp(proto.MSP_ELQ_POSE, fr))
        self.read()

    def on_setpoint(self, m):
        try:
            v = [float(x) for x in m.data.split()]
        except ValueError:
            return
        if len(v) == 6 and all(math.isfinite(x) for x in v):
            self.sp_rx = (time.time(), v[:3], v[3:])

    def setpoint_now(self, now):
        if self.sp_rx is None or now - self.sp_rx[0] > 0.25:
            return None
        t, p, v = self.sp_rx
        return ([p[k] + v[k] * (now - t) for k in range(3)], v)

    def on_cmd(self, m):
        parts = m.data.split()
        if not parts:
            return
        c = parts[0]
        if len(parts) > 2 and parts[-1] not in (self.n, 'all'):
            return
        if c == 'arm':
            self.armed_req = True
        elif c == 'disarm':
            self.armed_req = False
        elif c == 'enable':
            self.enable_req = True
        elif c == 'disable':
            self.enable_req = False
        elif c in proto.CMD:
            if c == 'start':
                self.t0_host = int(float(parts[1]) * 1e6) & 0xffffffff
            self.cmd = proto.CMD[c]
            self.cmd_seq = (self.cmd_seq + 1) & 0xff
        self.get_logger().info(f'{self.n}: command {m.data}')

    def on_params(self, m):
        self.params.update(json.loads(m.data))
        self.upload_params()

    def upload_params(self):
        for f in proto.setpar_frames(self.params):
            self.send(proto.msp(proto.MSP_ELQ_SETPAR, f), must=True)
            time.sleep(0.03)
        self.params_ok = False
        self.chunk_ok = {first: False for first in range(0, len(proto.PARAMS), 14)}
        self.par_retries = 0
        for first in self.chunk_ok:
            self.send(proto.msp(proto.MSP_ELQ_GETPAR, bytes([first])), must=True)
            time.sleep(0.01)

    def check_params(self, p):
        first, cnt = p[0], p[1]
        vals = [np.frombuffer(p[6 + 4 * i:10 + 4 * i], '<f4')[0] for i in range(cnt)]
        bad = []
        for i, v in enumerate(vals):
            name = proto.PARAMS[first + i][0]
            if name in self.params and abs(float(v) - float(self.params[name])) > 1e-4 * max(1.0, abs(float(self.params[name]))):
                bad.append((name, float(v), self.params[name]))
        if not hasattr(self, 'chunk_ok'):
            return
        if bad:
            self.chunk_ok[first] = False
            if self.par_retries < 5:
                self.par_retries += 1
                self.get_logger().warn(f'{self.n}: parameter read-back mismatch {bad}: re-sending them (try {self.par_retries})')
                for f in proto.setpar_frames({nm: self.params[nm] for nm, _, _ in bad}):
                    self.send(proto.msp(proto.MSP_ELQ_SETPAR, f), must=True)
                    time.sleep(0.03)
                self.send(proto.msp(proto.MSP_ELQ_GETPAR, bytes([first])), must=True)
            else:
                self.get_logger().error(f'{self.n}: parameter read-back still wrong after 5 re-sends {bad}: NOT ok')
            return
        self.chunk_ok[first] = True
        if all(self.chunk_ok.values()) and not self.params_ok:
            self.params_ok = True
            self.get_logger().info(f'{self.n}: parameters checked on the drone, every chunk (crc {struct_crc(p):08x})')

    def tick_10hz(self):
        if self.sock is None or time.time() - self.t_last_rx > 3.0:
            self.get_logger().warn(f'{self.n}: no reply for 3 s, reconnecting')
            try:
                if self.sock is not None:
                    self.sock.close()
            except OSError:
                pass
            self.sock = None
            try:
                self.connect()
                self.clock = proto.ClockSync()
                self.stat_sent.clear()
                self.pend, self.pend_stat = b'', 0
            except OSError as e:
                self.get_logger().warn(f'{self.n}: reconnect failed: {e}')
            self.t_last_rx = time.time()
            return
        st = self.status['state'] if self.status else 'OFF'
        if st in ('LANDED', 'KILLED') and self.armed_req:
            self.armed_req = False
            self.enable_req = False
            self.get_logger().info(f'{self.n}: {st} -> disarm')
        rc = proto.msp(proto.MSP_SET_RAW_RC, rc_frame(self.armed_req, self.enable_req))
        self.queue(rc)
        self.tick_n += 1
        t1 = now_us()
        if self.bundle and self.tick_n % self.stat_div == 0:
            self.queue(proto.msp(proto.MSP_ELQ_STATUS), stat=True)
        elif self.tick_n % self.stat_div == 0 and self.send(proto.msp(proto.MSP_ELQ_STATUS)):
            self.stat_sent[t1] = t1
            if len(self.stat_sent) > 20:
                self.stat_sent.pop(min(self.stat_sent))
        if self.armed_req and self.arm_req_t is None:
            self.arm_req_t = time.time()
        elif not self.armed_req:
            self.arm_req_t = None
        if self.arm_div and self.tick_n % self.arm_div == 0:
            self.queue(proto.msp(MSP_STATUS_STOCK))
        if self.diag_div and self.tick_n % self.diag_div == 0:
            self.queue(proto.msp(proto.MSP_ELQ_DIAG))
        if (self.armed_req or self.att_always) and self.fc_div and self.tick_n % self.fc_div == 0:
            for c in self.fc_set:
                self.queue(proto.msp(c))
        self.read()

    def tick_1hz(self):
        self.queue(proto.msp(MSP_ANALOG))

    def on_status(self, st):
        rtt = self.clock.rtt_min / 1000.0 if self.clock.rtt_min else float('nan')
        vb = self.vbat[-1] if self.vbat else float('nan')
        self.w.writerow([f'{time.time():.3f}', st['state'], st['flags'], st['fault'], *st['est'], *st['vel'], *st['ref'], *st['bias'],
                         st['hover'], *st['rc'], st['pose_age'], st['tau'], st['poses'], st['refused'], f'{rtt:.1f}', st['clock_off'],
                         st['oneway_minus_used_ms'], st['t0_echo'], vb, self.dropped, f"{st['t_fc'] / 1e6:.3f}",
                         f"{((self.yaw_deg - self.yaw_ref + 180.0) % 360.0 - 180.0):.2f}" if (self.yaw_deg is not None and self.yaw_ref is not None) else 'nan'])
        out = dict(st, name=self.n, rtt_ms=rtt, vbat=vb, dropped=self.dropped, params_ok=self.params_ok,
                   flag_names=proto.flag_names(st['flags']), floor=self.floor)
        self.pub.publish(String(data=json.dumps(out)))

    def close(self):
        if self.sock is None:
            return
        t = time.time()
        while time.time() - t < 0.5:
            self.read()
            time.sleep(0.02)
        try:
            self.sock.shutdown(socket.SHUT_WR)
        except OSError:
            pass
        self.sock.close()
        self.sock = None
        self.csv.close()
        if self.vbat:
            self.get_logger().info(f'{self.n}: battery first {self.vbat[0]:.2f} V, lowest {min(self.vbat):.2f} V, last {self.vbat[-1]:.2f} V')


def struct_crc(p):
    return int.from_bytes(p[2:6], 'little')


def rc_frame(armed, enabled):
    import struct
    return struct.pack('<8H', 1500, 1500, 1000, 1500, 2000, 1800 if enabled else 1000, 1000, 1500 if armed else 1000)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('config')
    ap.add_argument('--params', help='yaml of parameter overrides (gains, kf, mission)')
    ap.add_argument('--log-dir', default=os.path.join(HERE, '..', 'scripts', 'flight_logs'))
    ap.add_argument('--pose-hz', type=float, default=30.0, help='poses sent to the drone per second')
    ap.add_argument('--stat-hz', type=float, default=5.0, help='status requests per second (RC frames stay at 10 Hz)')
    ap.add_argument('--raw', action='store_true', help='feed the drone the unfiltered camera measurement (/whycon/raw)')
    ap.add_argument('--diag-hz', type=float, default=10.0, help='estimator diagnostics polls per second (0 = off)')
    ap.add_argument('--fc-hz', type=float, default=10.0, help='stock telemetry polls per second while armed (0 = off; < 10: attitude + motors only)')
    ap.add_argument('--arm-hz', type=float, default=0.0, help='poll the stock MSP_STATUS (armed bit + reason flags) this often; '
                    'logged as "arm" rows in _fc.csv (0 = off)')
    ap.add_argument('--att-always', action='store_true', help='poll the stock telemetry (--fc-hz) also while disarmed; att rows get the '
                    'camera heading in v3 (24 Nov compass test)')
    ap.add_argument('--bundle', action='store_true', help='send RC / status / battery polls in the same TCP write as the next pose '
                    '(one Wi-Fi frame per pose; same MSP frames to the flight controller; RC at most one pose period later)')
    ap.add_argument('--cam-yaw-const', action='store_true',
                    help='the camera heading is a constant placeholder (shapecam_ros_bridge.py --yaw-const): lock the heading '
                         'offset at arming and let the FC gyro heading turn the x/y corrections (uploads yaw_k 0, yaw_est 0)')
    ap.add_argument('--pose-avg', action='store_true', help='send the mean of the camera poses since the last send (at their mean capture time)')
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config))
    params = dict(yaml.safe_load(open(a.params)) or {}) if a.params else {}
    params.update((cfg.get('elq') or {}).get('params') or {})
    if a.cam_yaw_const:
        params.update(yaw_k=0.0, yaw_est=0.0)
    rclpy.init()
    node = ElqLink(cfg, params, a.log_dir, a.pose_hz, a.stat_hz, raw=a.raw, pose_avg=a.pose_avg, diag_hz=a.diag_hz, fc_hz=a.fc_hz, bundle=a.bundle, arm_hz=a.arm_hz, att_always=a.att_always)
    if params:
        node.upload_params()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
