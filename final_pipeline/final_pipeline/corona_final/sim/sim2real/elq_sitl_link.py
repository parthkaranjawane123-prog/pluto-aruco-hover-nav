#!/usr/bin/env python3
import argparse
import collections
import csv
import json
import math
import os
import random
import socket
import struct
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros', 'pluto_control'))
import elq_sim as E
sys.path.insert(0, os.path.join(HERE, '..', '..', 'swarm'))
import simclock

import rclpy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String

MSP_SET_RAW_RC, MSP_RAW_IMU, MSP_MOTOR, MSP_ATTITUDE = 200, 102, 104, 108
FLAGS = dict(active=0x1, pose_ok=0x2, clock_ok=0x4, baro=0x8, tof=0x10, rx_lost=0x20, blind=0x40, mis_ok=0x80,
             started=0x100, disarm_req=0x200, sat_z=0x400, sat_xy=0x800, gated=0x1000)
CAM_TO_LAPTOP = (76.8, 27.1, 1.318)


def msp(cmd, payload=b''):
    body = bytes([len(payload), cmd]) + payload
    c = 0
    for b in body:
        c ^= b
    return b'$M<' + body + bytes([c])


class MspParser:
    def __init__(self):
        self.buf = b''

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b'$M>')
            if i < 0 or len(self.buf) < i + 6:
                self.buf = self.buf[i:] if i >= 0 else b''
                return out
            n, cmd = self.buf[i + 3], self.buf[i + 4]
            if len(self.buf) < i + 6 + n:
                self.buf = self.buf[i:]
                return out
            out.append((cmd, self.buf[i + 5:i + 5 + n]))
            self.buf = self.buf[i + 6 + n:]


def cam_heading(yaw_enu):
    return E.wrap_pi(-(yaw_enu + math.pi / 2))


class SitlLink(Node):
    def __init__(self, a, params):
        super().__init__(f'elq_sitl_link_{a.name}',
                         parameter_overrides=[Parameter('use_sim_time', value=True)] if simclock.ON else [])
        simclock.attach(self)
        self.n, self.a = a.name, a
        p = E.default_params(xy_law_fw=1.0)
        self.known = set(p)
        for k, v in params.items():
            if k in self.known:
                p[k] = float(v)
        p['kf_use_baro'] = 0.0
        p['yaw_k'] = 0.0
        self.ctl = E.ElqController(p)
        self.rng = random.Random(hash(a.name) & 0xffff)
        self.params_ok = False
        self.armed_req = self.enable_req = False
        self.floor, self.floor_z = None, []
        self.yaw_deg, self.yaw_t, self.yaw_ref = None, 0.0, None
        self.imu = None
        self.R = None
        self.yaw_enu = 0.0
        self.acc_q = []
        self.gt = None
        self.gt_floor = None
        self.pose_q = collections.deque()
        self.t_pose_sent = 0.0
        self.t0_echo = 0
        self.t_mission = None
        self.blackouts = []
        for tok in (a.pose_blackout or '').split(','):
            if tok:
                t, d = tok.split(':')
                self.blackouts.append((float(t), float(d)))
        self.drift = None
        if a.ref_drift:
            t, d, xy = a.ref_drift.split(':')
            self.drift = (float(t), float(d), *(float(v) for v in xy.split(',')))
        self.drift_on = False
        self.stall = tuple(float(v) for v in a.stall.split(':')) if a.stall else None
        self.t_stream = None
        self.last_sp_rx = simclock.now()
        self.comm_cut = a.comm_cut
        self.t_mstart = None
        self.push = None
        if a.push:
            t_, d_, xy_ = a.push.split(':')
            self.push = (float(t_), float(d_), *(float(q) for q in xy_.split(',')))
        self.n_poses = self.n_refused = 0
        self.sock = socket.create_connection(('127.0.0.1', a.port), timeout=3.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.setblocking(False)
        self.parser = MspParser()
        os.makedirs(a.log_dir, exist_ok=True)
        stamp = a.stamp or time.strftime('%Y%m%d_%H%M%S')
        self.csv = open(os.path.join(a.log_dir, f'{stamp}_{self.n}_elq.csv'), 'w', newline='', buffering=1)
        self.w = csv.writer(self.csv)
        self.w.writerow(['t', 'state', 'flags', 'fault', 'x', 'y', 'h', 'vx', 'vy', 'vz', 'rx', 'ry', 'rh', 'bx', 'by', 'bz',
                         'hover', 'roll', 'pitch', 'thr', 'pose_age', 'tau', 'poses', 'refused', 'rtt_ms', 'clk_off',
                         'oneway_minus_used_ms', 't0_echo', 'vbat', 'dropped', 't_fc_s', 'cam_yaw_rel_deg'])
        self.fcw = csv.writer(open(os.path.join(a.log_dir, f'{stamp}_{self.n}_fc.csv'), 'w', newline='', buffering=1))
        self.fcw.writerow(['t', 'msg', 'v0', 'v1', 'v2', 'v3', 'v4', 'v5', 'v6', 'v7', 'v8', 'cam_yaw_rel_deg'])
        self.gtw = csv.writer(open(os.path.join(a.log_dir, f'{stamp}_{self.n}_gt.csv'), 'w', newline='', buffering=1))
        self.gtw.writerow(['t', 'state', 'gt_x', 'gt_y', 'gt_h', 'x', 'y', 'h', 'rx', 'ry', 'rh', 'roll', 'pitch', 'thr', 'yaw_rc',
                           'pose_age', 'blackout', 'heading_deg'])
        ns, sim_pre = f'/{self.n}', ('' if a.sim == 'pluto_1' else f'/{a.sim}')
        if a.cam_model == 'render':
            self.create_subscription(PoseArray, f'/{a.sim}/whycon/poses', self.on_pose, 20)
            self.create_subscription(Float64, f'/{a.sim}/tag/yaw', self.on_yaw, 20)
        else:
            self.create_timer(1.0 / a.cam_hz, self.tick_camera)
        self.create_subscription(Imu, f'{sim_pre}/pluto/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, f'{sim_pre}/pluto/odometry', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, f'{ns}/elq/cmd', self.on_cmd, 10)
        self.create_subscription(String, f'/{a.name}/elq/setpoint', self.on_setpoint, 20)
        self.create_subscription(String, '/swarm/elq/cmd', self.on_cmd, 10)
        self.create_subscription(String, f'{ns}/elq/params', self.on_params, 10)
        self.pub = self.create_publisher(String, f'{ns}/elq/status', 10)
        self.create_timer(0.01, self.tick_100hz)
        self.create_timer(0.1, self.tick_10hz)
        self.create_timer(0.2, self.tick_status)
        self.create_timer(0.02, self.tick_gt)
        self.get_logger().info(f'{self.n}: sim drone {a.sim}, firmware 127.0.0.1:{a.port}, firmware x/y law, '
                               f'{len(params)} params from {a.params}')

    def on_yaw(self, m):
        self.yaw_deg, self.yaw_t = float(m.data), simclock.now()

    def on_imu(self, m):
        if self.R is None:
            return
        f = m.linear_acceleration
        self.acc_q.append(E.acc_up_from_imu(self.R, (f.x, f.y, f.z)))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        roll, pitch, yaw_c, self.R = E.tilt_from_quat(q.x, q.y, q.z, q.w)
        self.imu = (roll, pitch, cam_heading(-yaw_c), 0.0)
        self.yaw_enu = -yaw_c
        p = m.pose.pose.position
        if self.gt_floor is None:
            self.gt_floor = p.z
        self.gt = (-p.y, -p.x, p.z - self.gt_floor)

    def tick_camera(self):
        if self.gt is None:
            return
        a, now = self.a, simclock.now()
        self.yaw_deg, self.yaw_t = math.degrees(self.yaw_enu), now
        if self.yaw_ref is None and self.armed_req:
            self.yaw_ref = self.yaw_deg
        if self.ctl.st in (E.OFF, E.IDLE) and not self.armed_req:
            self.floor = 0.0
        x = self.gt[0] + self.rng.gauss(0.0, a.cam_sigma_xy)
        y = self.gt[1] + self.rng.gauss(0.0, a.cam_sigma_xy)
        h = self.gt[2] + self.rng.gauss(0.0, a.cam_sigma_z)
        yaw = E.wrap_pi(cam_heading(self.yaw_enu) + self.rng.gauss(0.0, math.radians(a.cam_sigma_yaw_deg)))
        lat = max(0.0, self.rng.gauss(a.cam_latency_ms, a.cam_jitter_ms)) / 1000.0
        deliver = now + lat + self.rng.uniform(0.002, 0.008)
        self.pose_q.append((deliver, now, x, y, h, yaw))

    def on_pose(self, m):
        if not m.poses:
            return
        p = m.poses[0].position
        st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        now = simclock.now()
        t_cap = st if 0.0 <= now - st < 0.5 else now
        if self.ctl.st in (E.OFF, E.IDLE) and not self.armed_req:
            self.floor_z.append(p.z)
            self.floor_z = self.floor_z[-60:]
            self.floor = float(np.median(self.floor_z))
        if self.floor is None:
            return
        yaw_ok = self.yaw_deg is not None and now - self.yaw_t < 0.5
        if yaw_ok and self.yaw_ref is None and self.armed_req:
            self.yaw_ref = self.yaw_deg
        yaw = cam_heading(math.radians(self.yaw_deg)) if yaw_ok else None
        k, th = CAM_TO_LAPTOP[1], CAM_TO_LAPTOP[2]
        lat = (CAM_TO_LAPTOP[0] + self.rng.gammavariate(k, th)) / 1000.0
        deliver = max(now, t_cap + lat) + self.rng.uniform(0.002, 0.008)
        cxy, cz = self.a.cam_scale_xy, self.a.cam_scale
        x, y = p.x / 10.0 / cxy, p.y / 10.0 / cxy
        hb_a, hb_b = (float(v) for v in self.a.cam_h_bias.split(','))
        h = (self.floor - p.z) / 10.0 / cz / (1.0 + hb_a + hb_b * (x * x + y * y))
        self.pose_q.append((deliver, t_cap, x, y, h, yaw))

    def in_blackout(self, now):
        start = self.t_mission if self.t_mission is not None else self.t_stream
        if start is None:
            return False
        tm = now - start
        return any(t <= tm < t + d for t, d in self.blackouts)

    def on_setpoint(self, m):
        if self.cut():
            return
        try:
            v = [float(x) for x in m.data.split()]
        except ValueError:
            return
        if self.ctl.st == E.STREAM and self.t_stream is None:
            self.t_stream = simclock.now()
        if self.stall and self.t_stream is not None:
            T, D = self.stall
            if T <= simclock.now() - self.t_stream < T + D:
                if not getattr(self, '_stall_said', False):
                    self._stall_said = True
                    self.get_logger().warn(f'{self.n}: INJECTED stall for {D:.0f} s (setpoints ignored)')
                return
        if self.push and self.t_stream is not None:
            T, D, dx, dy = self.push
            k = min(1.0, max(0.0, (simclock.now() - self.t_stream - T) / D))
            v[0] += k * dx; v[1] += k * dy
        if len(v) == 6 and all(math.isfinite(x) for x in v):
            self.last_sp_rx = simclock.now()
            self.ctl.set_stream(self.ctl.t_tick or simclock.now(), v[:3], v[3:])

    def on_cmd(self, m):
        if self.cut():
            return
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
        elif c == 'start':
            t0 = float(parts[1])
            self.t0_echo = int(t0 * 1e6) & 0xffffffff
            self.ctl.command('start', t0=t0)
        elif c in ('takeoff', 'land', 'hold', 'kill', 'stream'):
            self.ctl.command(c)
        self.get_logger().info(f'{self.n}: command {m.data}')

    def on_params(self, m):
        vals = {k: float(v) for k, v in json.loads(m.data).items() if k in self.known}
        self.ctl.set_param(**vals)
        self.params_ok = True
        self.get_logger().info(f'{self.n}: {len(vals)} parameters set')

    def send(self, frame):
        try:
            self.sock.send(frame)
        except (BlockingIOError, InterruptedError, OSError):
            pass

    def read(self):
        try:
            while True:
                b = self.sock.recv(4096)
                if not b:
                    break
                for cmd, p in self.parser.feed(b):
                    self.on_reply(cmd, p)
        except (BlockingIOError, InterruptedError, OSError):
            pass

    def on_reply(self, cmd, p):
        if cmd == MSP_RAW_IMU and len(p) >= 18:
            v, nm = struct.unpack('<9h', p[:18]), 'imu'
        elif cmd == MSP_MOTOR and len(p) >= 8:
            v, nm = struct.unpack('<4H', p[:8]), 'motor'
        elif cmd == MSP_ATTITUDE and len(p) >= 6:
            v, nm = struct.unpack('<3h', p[:6]), 'att'
        else:
            return
        self.fcw.writerow([f'{simclock.now():.3f}', nm, *v, *([''] * (9 - len(v))), f'{self.cam_yaw_rel():.2f}'])

    def cam_yaw_rel(self):
        if self.yaw_deg is None or self.yaw_ref is None:
            return float('nan')
        return (self.yaw_deg - self.yaw_ref + 180.0) % 360.0 - 180.0

    def tick_100hz(self):
        now = simclock.now()
        due = None
        while self.pose_q and self.pose_q[0][0] <= now:
            due = self.pose_q.popleft()
        if due is not None and now - self.t_pose_sent >= 1.0 / 30.0 - 0.004 and not self.in_blackout(now) and not self.cut():
            self.t_pose_sent = now
            _, t_cap, x, y, h, yaw = due
            self.ctl.push_pose(t_cap, x, y, h, yaw, t_rx=now)
            self.n_poses += 1
        if self.imu is None:
            return
        roll, pitch, hdg, _ = self.imu
        acc = float(np.mean(self.acc_q)) if self.acc_q else 0.0
        self.acc_q = []
        out = self.ctl.update(E.ElqIn(t=now, roll=roll, pitch=pitch, yaw=hdg, acc_up=acc,
                                      armed=self.armed_req, enable=self.enable_req,
                                      host_rc=(1500, 1500, 1000, 1500)))
        if self.ctl.st == E.MISSION and self.t_mission is None:
            self.t_mission = now
        if self.drift and self.t_mission is not None and not self.drift_on:
            self.drift_on = True
            T, D, dx, dy = self.drift
            ev, t_m = self.ctl.mis.eval, self.t_mission

            def drifted(tau, ev=ev):
                pp, vv, aa = ev(tau)
                k = min(1.0, max(0.0, (simclock.now() - t_m - T) / D))
                k = k * k * (3 - 2 * k)
                return [pp[0] + k * dx, pp[1] + k * dy, pp[2]], vv, aa
            self.ctl.mis.eval = drifted
            self.get_logger().warn(f'{self.n}: INJECTED reference drift ({dx:+.2f}, {dy:+.2f}) m from {T:.0f} s over {D:.0f} s')
        if out.disarm and self.armed_req:
            self.armed_req = self.enable_req = False
            self.get_logger().info(f'{self.n}: {E.STATE_NAMES[self.ctl.st]} -> disarm')
        rc = out.rc if out.active else (1500, 1500, 1000, 1500)
        frame = struct.pack('<8H', *[int(v) for v in rc], 2000, 1800 if self.enable_req else 1000, 1000,
                            1500 if self.armed_req else 1000)
        self.send(msp(MSP_SET_RAW_RC, frame))
        self.read()

    def tick_10hz(self):
        if self.armed_req:
            for c in (MSP_ATTITUDE, MSP_RAW_IMU, MSP_MOTOR):
                self.send(msp(c))
        self.read()

    def status(self):
        c, Es = self.ctl, self.ctl.est
        e = Es.at(0) if Es.hist else None
        now = simclock.now()
        age = (c.t_tick - Es.t_last_pose) if (Es.have_pose and c.t_tick) else 99.0
        fl = 0
        fl |= FLAGS['active'] if c.st != E.OFF else 0
        fl |= FLAGS['pose_ok'] if age < 0.3 else 0
        fl |= FLAGS['clock_ok']
        fl |= FLAGS['blind'] if age > 0.5 else 0
        fl |= FLAGS['mis_ok'] if c.mis.check() else 0
        fl |= FLAGS['started'] if c.t0_valid else 0
        fl |= FLAGS['sat_z'] if c.sat_z else 0
        fl |= FLAGS['sat_xy'] if c.sat_xy else 0
        est = (e.sx[0], e.sy[0], e.sz[0]) if e is not None else (0.0, 0.0, 0.0)
        vel = (e.sx[1], e.sy[1], e.sz[1]) if e is not None else (0.0, 0.0, 0.0)
        bias = (e.sx[2], e.sy[2], c.bz) if e is not None else (0.0, 0.0, 0.0)
        return dict(state=E.STATE_NAMES[c.st], state_i=c.st, flags=fl, fault=c.fault,
                    est=[round(v, 4) for v in est], vel=[round(v, 4) for v in vel], ref=[round(v, 4) for v in c.ref],
                    bias=[round(v, 4) for v in bias], hover=round(c.hover), rc=[c.rc[0], c.rc[1], c.rc[2]],
                    pose_age=round(age, 3), tau=round(c.mis_tau, 3), poses=self.n_poses, refused=Es.refused,
                    clock_off=0, oneway_minus_used_ms=0.0, t0_echo=self.t0_echo, t_fc=int(now * 1e6) & 0xffffffff,
                    name=self.n, rtt_ms=4.0, vbat=float('nan'), dropped=0, params_ok=self.params_ok,
                    flag_names=[k for k, v in FLAGS.items() if fl & v], floor=self.floor)

    def tick_status(self):
        st = self.status()
        self.w.writerow([f'{simclock.now():.3f}', st['state'], st['flags'], st['fault'], *st['est'], *st['vel'], *st['ref'],
                         *st['bias'], st['hover'], *st['rc'], st['pose_age'], st['tau'], st['poses'], st['refused'],
                         st['rtt_ms'], st['clock_off'], st['oneway_minus_used_ms'], st['t0_echo'], 'nan', 0,
                         f"{st['t_fc'] / 1e6:.3f}", f'{self.cam_yaw_rel():.2f}'])
        if self.cut():
            return
        self.pub.publish(String(data=json.dumps(st)))

    def cut(self):
        if self.comm_cut is None:
            return False
        if self.t_mstart is None and self.ctl.st in (E.MISSION, E.STREAM):
            self.t_mstart = simclock.now()
        on = self.t_mstart is not None and simclock.now() - self.t_mstart >= self.comm_cut
        if on and not getattr(self, '_cut_said', False):
            self._cut_said = True
            self.get_logger().warn(f'{self.n}: INJECTED communication loss (link silent from now on)')
        return on

    def tick_gt(self):
        if self.gt is None or not self.ctl.est.hist:
            return
        c, e = self.ctl, self.ctl.est.at(0)
        age = (c.t_tick - c.est.t_last_pose) if c.est.have_pose else 99.0
        hdg = math.degrees(self.imu[2]) if self.imu else float('nan')
        self.gtw.writerow([f'{simclock.now():.3f}', E.STATE_NAMES[c.st], *[f'{v:.4f}' for v in self.gt],
                           f'{e.sx[0]:.4f}', f'{e.sy[0]:.4f}', f'{e.sz[0]:.4f}', *[f'{v:.4f}' for v in c.ref],
                           *c.rc, f'{age:.3f}', int(self.in_blackout(simclock.now())), f'{hdg:.2f}'])

    def close(self):
        try:
            self.send(msp(MSP_SET_RAW_RC, struct.pack('<8H', 1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000)))
            self.sock.close()
        except OSError:
            pass
        self.csv.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', required=True, help='drone name the runner uses (drone1..4)')
    ap.add_argument('--sim', required=True, help='Gazebo drone (pluto_1..4)')
    ap.add_argument('--port', type=int, required=True, help='firmware SITL MSP port')
    ap.add_argument('--params', default=os.path.join(HERE, 'real_config', 'params_0441.yaml'))
    ap.add_argument('--log-dir', default=os.path.join(HERE, '..', '..', 'logs', 'sim2real', 'logs'))
    ap.add_argument('--stamp', default=None)
    ap.add_argument('--cam-scale', type=float, default=1.047, help='sim camera PnP depth scale (est / true), 1 = none')
    ap.add_argument('--cam-scale-xy', type=float, default=1.012, help='sim camera lateral scale (est / true)')
    ap.add_argument('--cam-model', choices=['synthetic', 'render'], default='synthetic',
                    help="synthetic = modelled camera (truth + noise + latency); render = Gazebo image + AprilTag")
    ap.add_argument('--cam-hz', type=float, default=60.0, help='synthetic camera frame rate')
    ap.add_argument('--cam-sigma-xy', type=float, default=0.0003, help='synthetic camera x/y noise SD, m')
    ap.add_argument('--cam-sigma-z', type=float, default=0.0005, help='synthetic camera height noise SD, m')
    ap.add_argument('--cam-sigma-yaw-deg', type=float, default=0.5, help='synthetic camera heading noise SD, deg')
    ap.add_argument('--cam-latency-ms', type=float, default=20.0, help='synthetic camera capture -> laptop latency, mean')
    ap.add_argument('--cam-jitter-ms', type=float, default=3.0, help='synthetic camera latency SD')
    ap.add_argument('--cam-h-bias', default='0.015,0.045', help='a,b: off-axis height scale 1 + a + b r^2 removed')
    ap.add_argument('--push', default='', help='T:D:DX,DY streamed setpoints shifted by (DX, DY) m, ramped in over D s, T s '
                    'after entering STREAM (a drone that cannot follow its path: wind, a bias)')
    ap.add_argument('--comm-cut', type=float, default=None,
                    help='T: the link goes silent T s after the mission starts (no status out, no commands / setpoints in)')
    ap.add_argument('--stall', default='', help='T:D this drone ignores streamed setpoints for D s, T s after entering STREAM '
                    '(it stalls where it is: the conflict guard demo fault)')
    ap.add_argument('--ref-drift', default='', help='T:D:DX,DY mission reference drifts by (DX, DY) m over D s, T s after MISSION entry')
    ap.add_argument('--pose-blackout', default='', help='T:D[,T:D] s after MISSION entry: no poses for D s')
    a = ap.parse_args()
    params = dict(yaml.safe_load(open(a.params)) or {}) if a.params else {}
    rclpy.init()
    node = SitlLink(a, params)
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
