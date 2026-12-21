#!/usr/bin/env python3
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Vector3
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

from drona.msg import ControlState
from rclpy.qos import DurabilityPolicy, QoSProfile

sys.path.insert(0, os.environ.get('PLUTO_SWARM_SCRIPTS', os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'pluto_swarm', 'scripts')))
import waypoint_plan as wp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import trajectory as tr
import gcs_mission

FLYING, LANDING, DISARMED = 3, 4, 0


WAVE_CRESTS_PER_LAP = 3


def s_curve(L, vmax, amax):
    if L <= 1e-6:
        return 0.0, (lambda t: 1.0)
    v = min(vmax, math.sqrt(2.0 * amax * L / math.pi))
    ta = math.pi * v / (2.0 * amax)
    da = v * ta / 2.0
    tc = max(0.0, (L - 2.0 * da) / v)
    dur = 2.0 * ta + tc

    def dist(t):
        t = min(max(t, 0.0), dur)
        if t < ta:
            return v / 2.0 * (t - ta / math.pi * math.sin(math.pi * t / ta))
        if t < ta + tc:
            return da + v * (t - ta)
        r = dur - t
        return L - v / 2.0 * (r - ta / math.pi * math.sin(math.pi * r / ta))
    return dur, (lambda t: dist(t) / L)


def plan(cfg, spots):
    T = cfg['trajectory']
    r, n = float(T['radius_m']), len(spots)
    spots = np.asarray(spots, float).reshape(-1, 2)
    cfg_xy = dict(cfg, trajectory=dict(T, wave_amplitude_m=0.0))
    phases_1, centre = tr.plan(cfg_xy, tuple(spots[0]))
    circ = [(nm, d, f) for nm, d, f in phases_1 if nm.startswith('circle')]
    tt, xyz, t0 = [], [], 0.0
    for _, d, f in circ:
        for t in np.arange(0.0, d, 0.01):
            tt.append(t0 + t); xyz.append(f(t))
        t0 += d
    tt.append(t0); xyz.append(circ[-1][2](circ[-1][1]))
    tt, xyz = np.array(tt), np.array(xyz)
    ang = np.unwrap(np.arctan2(xyz[:, 1] - centre[1], xyz[:, 0] - centre[0]))
    a0 = ang[0]
    S = np.maximum.accumulate(r * (ang - a0))
    S *= round(S[-1] / (2.0 * math.pi * r)) * 2.0 * math.pi * r / S[-1]
    L_tot = S[-1]
    lap = 2.0 * math.pi * r
    n_laps = int(round(L_tot / lap))
    gap = lap / n
    A, H = float(T.get('wave_amplitude_m', 0.0)), float(T['height_m'])
    m = int(T.get('wave_crests_per_lap', WAVE_CRESTS_PER_LAP))
    v_max = max([float(x) for x in (T.get('circle_speeds_mps') or [])] or [float(T['speed_mps'])])
    vz_peak = A * m * v_max / r
    if vz_peak > min(float(cfg['controller']['vz_up_max']), float(cfg['controller']['vz_down_max'])):
        raise ValueError(f'wave: peak vertical speed {vz_peak:.3f} m/s exceeds the controller limits; '
                         f'fewer crests or a smaller amplitude')

    def on_path(s):
        s = np.mod(np.atleast_1d(np.asarray(s, float)), n_laps * lap)
        a = a0 + s / r
        z = H + A * np.sin(m * s / r)
        return np.c_[centre[0] + r * np.cos(a), centre[1] + r * np.sin(a), z]

    slot_ang = np.array([a0 - k * gap / r for k in range(n)])
    spot_ang = np.arctan2(spots[:, 1] - centre[1], spots[:, 0] - centre[0])
    best = None
    for shift in range(n):
        order = np.argsort(spot_ang)
        slot_order = np.argsort(np.mod(slot_ang, 2 * math.pi))
        k_of = np.empty(n, int)
        for a_i, b_i in zip(order, np.roll(slot_order, shift)):
            k_of[a_i] = b_i
        cost = sum(np.linalg.norm(on_path(-k_of[i] * gap)[0, :2] - spots[i]) for i in range(n))
        if best is None or cost < best[0]:
            best = (cost, k_of)
    k_of = best[1]
    lag = -k_of * gap

    leg_cfg = dict(vmax=float(T['vmax']), amax=float(T['amax']), alat=float(T['alat']))
    climb_cfg = dict(leg_cfg, vmax=float(T.get('climb_vmax', T['vmax'])), amax=float(T.get('climb_amax', T['amax'])))

    def leg(a, b, c=leg_cfg):
        if not T.get('smooth_legs', False):
            Lg = wp.make_leg([list(p) for p in a], [list(p) for p in b], c)
            return Lg['duration'], (lambda t, Lg=Lg: np.asarray(wp.leg_positions(Lg, t), float))
        a, b = np.asarray(a, float), np.asarray(b, float)
        dur, prog = s_curve(float(np.max(np.linalg.norm(b - a, axis=1))), c['vmax'], c['amax'])
        return dur, (lambda t: a + np.outer(np.full(len(a), prog(t)), np.ones(3)) * (b - a))

    def hold(p, d):
        p = np.asarray(p, float).copy()
        return d, (lambda t, p=p: p)

    slots = on_path(lag)
    ground, up = np.c_[spots, np.zeros(n)], np.c_[spots, np.full(n, H)]
    out = [('climb',) + leg(ground, up, climb_cfg), ('to_ring',) + leg(up, slots), ('hold',) + hold(slots, float(T['hold_s']))]
    t_start = 0.0
    for nm, d, _ in circ:
        f = (lambda t, ts=t_start: on_path(np.interp(ts + t, tt, S) + lag))
        out.append((nm, d, f))
        t_start += d
    end = on_path(L_tot + lag)
    low = end.copy()
    low[:, 2] = float(T['descend_to_m'])
    desc_cfg = dict(leg_cfg, vmax=float(T.get('descend_vmax', T['vmax'])), amax=float(T.get('descend_amax', T['amax'])))
    out += [('hold',) + hold(end, float(T['hold_s'])), ('descend',) + leg(end, low, desc_cfg)]
    return out, centre, slots, k_of


def plan_line(cfg, spots):
    T = cfg['trajectory']
    spots = np.asarray(spots, float).reshape(-1, 2)
    n = len(spots)
    H, A = float(T['height_m']), float(T.get('wave_amplitude_m', 0.0))
    sp, P = float(T['line_spacing_m']), float(T['wave_period_s'])
    waves = max(2, int(T.get('line_wave_periods', 3)))
    k_of = np.empty(n, int)
    k_of[np.argsort(spots[:, 0])] = np.arange(n)
    slots = np.c_[(k_of - (n - 1) / 2.0) * sp, np.zeros(n), np.full(n, H)]
    phase = 2.0 * math.pi * k_of / max(1, n)
    leg_cfg = dict(vmax=float(T['vmax']), amax=float(T['amax']))
    climb_cfg = dict(vmax=float(T.get('climb_vmax', T['vmax'])), amax=float(T.get('climb_amax', T['amax'])))

    def leg(a, b, c=leg_cfg):
        a, b = np.asarray(a, float), np.asarray(b, float)
        dur, prog = s_curve(float(np.max(np.linalg.norm(b - a, axis=1))), c['vmax'], c['amax'])
        return dur, (lambda t: a + prog(t) * (b - a))

    def hold(p, d):
        p = np.asarray(p, float).copy()
        return d, (lambda t, p=p: p)

    D = waves * P

    def wave(t):
        r = 1.0 if P <= t <= D - P else 0.5 * (1.0 - math.cos(math.pi * min(t, D - t) / P))
        out = slots.copy()
        out[:, 2] = H + A * r * np.sin(2.0 * math.pi * t / P - phase)
        return out

    ground, up = np.c_[spots, np.zeros(n)], np.c_[spots, np.full(n, H)]
    low = slots.copy()
    low[:, 2] = float(T['descend_to_m'])
    out = [('climb',) + leg(ground, up, climb_cfg), ('to_line',) + leg(up, slots),
           ('hold',) + hold(slots, float(T['hold_s'])), ('wave', D, wave),
           ('hold',) + hold(slots, float(T['hold_s'])),
           ('descend',) + leg(slots, low, dict(vmax=float(T.get('descend_vmax', T['vmax'])), amax=float(T.get('descend_amax', T['amax']))))]
    return out, np.zeros(2), slots, k_of


def plan_mission(cfg, spots):
    return (plan_line if cfg['trajectory'].get('formation') == 'line' else plan)(cfg, spots)


class TrajectorySwarm(Node):
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def __init__(self, cfg, drones):
        super().__init__('trajectory_swarm')
        self.cfg, self.base_cfg, self.n = cfg, cfg, len(drones)
        self.wait_mission = os.environ.get('PLUTO_GCS_ARM') == '1'
        self.mission_rx = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/swarm/mission', self.on_mission, latched)
        self.names = [str(d['name']) for d in drones]
        self.st = [None] * self.n
        self.pub_sp, self.pub_v, self.pub_a, self.pub_tgt, self.pub_phase = [], [], [], [], []
        self.pub_plan = self.create_publisher(Path, '/swarm/plan', 1)
        for i, d in enumerate(drones):
            name, pre = self.names[i], (f"/{d['namespace']}" if d.get('namespace') else '')
            self.create_subscription(ControlState, f'{pre}/drone/control_state',
                                     lambda m, i=i: self.st.__setitem__(i, m), 10)
            self.pub_sp.append(self.create_publisher(Point, f'/{name}/drone/setpoint', 10))
            self.pub_v.append(self.create_publisher(Vector3, f'/{name}/drone/setpoint_velocity', 10))
            self.pub_a.append(self.create_publisher(Vector3, f'/{name}/drone/setpoint_accel', 10))
            self.pub_tgt.append(self.create_publisher(PointStamped, f'/swarm/{name}/target', 10))
            self.pub_phase.append(self.create_publisher(String, f'/{name}/trajectory/phase', 10))
        self.plan_msg = None
        self.pub_gcs = self.create_publisher(String, '/gcs/mission', 10)
        self.gcs_planned, self.gcs_state, self.gcs_preview_spots = None, 'idle', None
        self.create_timer(1.0, self.republish_plan)
        self.phases, self.t0, self.done = None, None, False
        self.paused_at, self.hold_p, self.last_p = None, None, None
        self.create_subscription(String, '/swarm/pause', self.on_pause, 10)
        self.create_timer(1.0 / float(cfg['trajectory']['rate_hz']), self.tick)
        self.get_logger().info(f'{self.names}: waiting for every controller to report FLYING')

    def on_pause(self, msg):
        if self.phases is None or self.done:
            return
        if msg.data == 'hold' and self.paused_at is None and self.last_p is not None:
            self.paused_at, self.hold_p = self.now_s(), self.last_p.copy()
            self.get_logger().info('GCS: hold, every drone stays on its current setpoint')
        elif msg.data == 'resume' and self.paused_at is not None:
            self.t0 += self.now_s() - self.paused_at
            self.paused_at = None
            self.get_logger().info('GCS: resume, the mission carries on where it paused')

    def on_mission(self, msg):
        if self.phases is not None:
            return
        try:
            cfg, err = gcs_mission.apply(self.base_cfg, json.loads(msg.data), self.n)
        except Exception as e:
            cfg, err = None, repr(e)
        if err:
            self.get_logger().error(f'GCS mission not used: {err}')
            return
        self.cfg, self.mission_rx, self.gcs_preview_spots = cfg, True, None
        self.get_logger().info(f'GCS mission: {gcs_mission.describe(cfg, self.n)}')

    def republish_plan(self):
        if self.plan_msg is not None:
            self.pub_plan.publish(self.plan_msg)
        if self.phases is None:
            self.preview_gcs_plan()
        self.publish_gcs()

    def gcs_paths(self, phases, step_m=0.05):
        pts = [[] for _ in range(self.n)]
        last = [None] * self.n
        for _, dur, fn in phases:
            for t in [*np.arange(0.0, dur, 0.05), dur]:
                p = fn(t)
                for i in range(self.n):
                    q = p[i]
                    if last[i] is None or np.linalg.norm(q - last[i]) >= step_m:
                        pts[i].append([round(float(c), 3) for c in q])
                        last[i] = q
        for i in range(self.n):
            q = [round(float(c), 3) for c in phases[-1][2](phases[-1][1])[i]]
            if pts[i] and pts[i][-1] != q:
                pts[i].append(q)
        return {str(i + 1): pts[i] for i in range(self.n)}

    def preview_gcs_plan(self):
        if self.wait_mission and not self.mission_rx:
            return
        if not all(s is not None and math.isfinite(s.est_x_m) and math.isfinite(s.est_y_m) for s in self.st):
            return
        spots = np.array([(s.est_x_m, s.est_y_m) for s in self.st])
        if self.gcs_preview_spots is not None and np.max(np.abs(spots - self.gcs_preview_spots)) < 0.03:
            return
        try:
            phases, _, _, _ = plan_mission(self.cfg, [tuple(p) for p in spots])
        except Exception as e:
            self.get_logger().warn(f'GCS plan preview failed: {e!r}', throttle_duration_sec=10)
            return
        self.gcs_preview_spots = spots
        self.gcs_planned = self.gcs_paths(phases)

    def publish_gcs(self):
        if self.gcs_planned is None:
            return
        T = self.cfg['trajectory']
        ids = list(range(1, self.n + 1))
        common = {'drones': self.n, 'height_m': float(T['height_m']), 'amplitude_m': float(T.get('wave_amplitude_m', 0.0))}
        if T.get('formation') == 'line':
            kind, name = 'line', 'Line formation'
            params = {'kind': 'line', **common, 'spacing_m': float(T['line_spacing_m']),
                      'period_s': float(T['wave_period_s']), 'waves': max(2, int(T.get('line_wave_periods', 3)))}
        else:
            speeds = [float(v) for v in (T.get('circle_speeds_mps') or [])] or [float(T['speed_mps'])]
            kind, name = 'circle', 'Circle formation'
            params = {'kind': 'circle', **common, 'radius_m': float(T['radius_m']),
                      'crests_per_lap': int(T.get('wave_crests_per_lap', WAVE_CRESTS_PER_LAP)),
                      'laps': len(speeds), 'speed_mps': ' / '.join(f'{v:g}' for v in speeds)}
        self.pub_gcs.publish(String(data=json.dumps({
            'name': name, 'kind': kind, 'state': self.gcs_state, 'active_drones': ids, 'configured_drones': ids,
            'planned': self.gcs_planned, 'reason': None, 'params': params,
            'duration_s': getattr(self, 'gcs_total', None)})))

    def tick(self):
        if self.phases is None:
            if all(s is not None and s.state == FLYING and math.isfinite(s.est_x_m) for s in self.st):
                spots = [(s.est_x_m, s.est_y_m) for s in self.st]
                if self.wait_mission and not self.mission_rx:
                    self.get_logger().warn('no GCS mission received: flying the config file\'s trajectory')
                self.phases, centre, slots, k_of = plan_mission(self.cfg, spots)
                self.t0 = self.now_s()
                total = sum(d for _, d, _ in self.phases)
                order = sorted(range(self.n), key=lambda i: k_of[i])
                self.get_logger().info(
                    f'{gcs_mission.describe(self.cfg, self.n) if self.cfg["trajectory"].get("formation") else "circle"}'
                    f' around ({centre[0]:+.2f}, {centre[1]:+.2f}); slots: ' +
                    ' -> '.join(f'{self.names[i]} ({slots[i, 0]:+.2f}, {slots[i, 1]:+.2f})' for i in order) + '; ' +
                    ', '.join(f'{p} {d:.1f} s' for p, d, _ in self.phases) + f'; total {total:.0f} s')
                self.write_plan()
                self.make_paths()
                self.gcs_planned, self.gcs_state = self.gcs_paths(self.phases), 'running'
                self.gcs_total = float(total)
                self.publish_gcs()
            return
        if self.paused_at is not None:
            z = Vector3()
            for i in range(self.n):
                if self.st[i] is not None and self.st[i].state in (LANDING, DISARMED):
                    continue
                x, y, h = (float(c) for c in self.hold_p[i])
                self.pub_sp[i].publish(Point(x=x, y=y, z=h))
                self.pub_v[i].publish(z)
                self.pub_a[i].publish(z)
                self.pub_phase[i].publish(String(data='hold'))
            return
        t = self.now_s() - self.t0
        v = acc = np.zeros((self.n, 3))
        for name, dur, f in self.phases:
            if t <= dur:
                p = f(t)
                a, b = max(0.0, t - 0.05), min(dur, t + 0.05)
                if b > a:
                    v = (f(b) - f(a)) / (b - a)
                if t - 0.1 >= 0.0 and t + 0.1 <= dur:
                    acc = (f(t + 0.1) - 2 * f(t) + f(t - 0.1)) / 0.01
                break
            t -= dur
        else:
            name, p = 'land', np.zeros((self.n, 3))
        if name != 'land':
            self.last_p = np.array(p, dtype=float)
        stamp = self.get_clock().now().to_msg()
        down = [s is not None and s.state in (LANDING, DISARMED) for s in self.st]
        if name != 'land' and all(down):
            self.get_logger().warn('every drone is landing or down before the end: trajectory aborted')
            self.gcs_state = 'aborted'
            self.publish_gcs()
            self.done = True
            return
        for i in range(self.n):
            if down[i] and name != 'land':
                continue
            x, y, h = (float(c) for c in p[i])
            self.pub_sp[i].publish(Point(x=x, y=y, z=h))
            self.pub_v[i].publish(Vector3(x=float(v[i, 0]), y=float(v[i, 1]), z=float(v[i, 2])))
            self.pub_a[i].publish(Vector3(x=float(acc[i, 0]), y=float(acc[i, 1]), z=float(acc[i, 2])))
            if name != 'land':
                m = PointStamped()
                m.header.stamp = stamp
                m.point = Point(x=x * 100, y=y * 100, z=h * 100)
                self.pub_tgt[i].publish(m)
            self.pub_phase[i].publish(String(data=name))
        if name == 'land' and all(s is not None and s.state == DISARMED for s in self.st):
            self.get_logger().info('every drone landed, trajectory done')
            self.gcs_state = 'complete'
            self.publish_gcs()
            self.done = True

    def make_paths(self):
        m = Path()
        m.header.frame_id = 'swarm'
        if self.cfg['trajectory'].get('formation') == 'line':
            pts = [fn(0.0)[i] for name, _, fn in self.phases if name == 'wave' for i in range(self.n)]
            curve = sorted(pts, key=lambda q: q[0])
        else:
            curve = [fn(t)[0] for name, dur, fn in self.phases if name.startswith('circle')
                     for t in np.arange(0.0, dur, 0.1)]
        for x, y, h in curve:
            ps = PoseStamped()
            ps.header.frame_id = 'swarm'
            ps.pose.position = Point(x=float(x), y=float(-y), z=float(h))
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        self.plan_msg = m
        self.republish_plan()

    def write_plan(self):
        d = os.path.expanduser(self.cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        files = [open(os.path.join(d, f'{stamp}_{nm}_plan.csv'), 'w') for nm in self.names]
        for f in files:
            f.write('t_s,phase,x_m,y_m,h_m\n')
        t0 = 0.0
        for name, dur, fn in self.phases:
            for t in np.arange(0.0, dur, 0.1):
                p = fn(t)
                for i, f in enumerate(files):
                    f.write(f'{t0 + t:.2f},{name},{p[i, 0]:.4f},{p[i, 1]:.4f},{p[i, 2]:.4f}\n')
            t0 += dur
        for f in files:
            f.close()
        self.get_logger().info(f'plans written to {d}/{stamp}_<name>_plan.csv')


def main():
    cfg = yaml.safe_load(open(sys.argv[1]))
    swarm_file = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith('-')
                                    else '~/.ros/pluto_swarm.yaml')
    drones = yaml.safe_load(open(swarm_file))['drones']
    rclpy.init()
    node = TrajectorySwarm(cfg, drones)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
