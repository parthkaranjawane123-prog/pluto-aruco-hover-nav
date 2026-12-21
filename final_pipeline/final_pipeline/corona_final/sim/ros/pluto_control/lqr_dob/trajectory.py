#!/usr/bin/env python3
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

sys.path.insert(0, os.environ.get('PLUTO_SWARM_SCRIPTS', os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'pluto_swarm', 'scripts')))
import oscillation_plan as op
import waypoint_plan as wp

FLYING, DISARMED = 3, 0


def plan(cfg, spot_xy):
    T = cfg['trajectory']
    H, r, v = float(T['height_m']), float(T['radius_m']), float(T['speed_mps'])
    lim = cfg['trajectory']['centre_limit_m']
    centre = np.array([max(-lim[0] + r, min(lim[0] - r, spot_xy[0])), max(-lim[1] + r, min(lim[1] - r, spot_xy[1]))])
    if T.get('centre_m') is not None:
        centre = np.array([float(T['centre_m'][0]), float(T['centre_m'][1])])
    leg_cfg = dict(vmax=float(T['vmax']), amax=float(T['amax']), alat=float(T['alat']))
    spot = np.array([spot_xy[0], spot_xy[1], 0.0])

    def leg(a, b):
        L = wp.make_leg([a], [b], leg_cfg)
        return L['duration'], (lambda t, L=L: tuple(wp.leg_positions(L, t)[0]))

    def hold(p, s):
        return s, (lambda t, p=tuple(p): p)

    if T.get('mode', 'circle') == 'steps':
        hs = [float(x) for x in T.get('step_heights_m', [1.0, 0.7, 1.2, 0.9])]
        hold_s = float(T.get('step_hold_s', 5.0))
        p0 = np.array([spot_xy[0], spot_xy[1], hs[0]])
        phases = [('climb',) + leg(spot, p0), ('hold',) + hold(p0, hold_s)]
        for h_prev, h in zip(hs, hs[1:]):
            a_, b_ = np.array([spot_xy[0], spot_xy[1], h_prev]), np.array([spot_xy[0], spot_xy[1], h])
            phases += [('step',) + leg(a_, b_), ('hold',) + hold(b_, hold_s)]
        last = np.array([spot_xy[0], spot_xy[1], hs[-1]])
        phases.append(('descend',) + leg(last, np.array([spot_xy[0], spot_xy[1], float(T['descend_to_m'])])))
        return phases, np.array(spot_xy)
    period = 2.0 * math.pi * r / v
    ramp = float(T['ramp_s'])
    amp = float(T.get('wave_amplitude_m', 0.0)) or 0.001
    freq = float(T.get('wave_frequency_hz', 0.05))
    s = op.load_settings({'controller': {'setpoint_speed_z': float(T.get('wave_max_vz_mps', 0.10)), 'setpoint_speed_xy': 0.10},
                          'oscillation': dict(enabled=True, amplitude=amp, frequency=freq, orbit=True,
                                              orbit_period_s=period, ramp_s=ramp, start_delay_s=0.0,
                                              duration_s=period + ramp, max_tracking_error=1.0)})
    ring_start = np.array([centre[0] + r, centre[1], H])
    orbit = op.Oscillation(s, [ring_start.tolist(), [centre[0] - r, centre[1], H]], orbit=True, max_speed_xy=1.0)
    ring_end = np.array(orbit.final_setpoints()[0])
    top_centre = np.array([centre[0], centre[1], H])
    phases = []
    climb_cfg = dict(leg_cfg, vmax=float(T.get('climb_vmax', T['vmax'])), amax=float(T.get('climb_amax', T['amax'])))
    Lc = wp.make_leg([spot], [spot + [0, 0, H]], climb_cfg)
    phases.append(('climb', Lc['duration'], (lambda t, L=Lc: tuple(wp.leg_positions(L, t)[0]))))
    phases.append(('to_ring',) + leg(spot + [0, 0, H], ring_start))
    phases.append(('hold',) + hold(ring_start, float(T['hold_s'])))
    speeds = [float(x) for x in (T.get('circle_speeds_mps') or [])]
    if not speeds:
        phases.append(('circle', s['duration_s'], lambda t: tuple(orbit.setpoints(t)[0])))
    else:
        start = ring_start
        for k, vk in enumerate(speeds):
            pk = 2.0 * math.pi * r / vk
            sk = op.load_settings({'controller': {'setpoint_speed_z': float(T.get('wave_max_vz_mps', 0.10)), 'setpoint_speed_xy': 0.10},
                                   'oscillation': dict(enabled=True, amplitude=amp, frequency=freq, orbit=True,
                                                       orbit_period_s=pk, ramp_s=ramp, start_delay_s=0.0,
                                                       duration_s=pk + ramp, max_tracking_error=1.0)})
            ok = op.Oscillation(sk, [start.tolist(), [centre[0] - r, centre[1], H]], orbit=True, max_speed_xy=1.0)
            phases.append((f'circle_{vk * 100:.0f}cms', sk['duration_s'], (lambda t, o=ok: tuple(o.setpoints(t)[0]))))
            start = np.array(ok.final_setpoints()[0])
        ring_end = start
    phases.append(('to_centre',) + leg(ring_end, top_centre))
    phases.append(('hold',) + hold(top_centre, float(T['hold_s'])))
    phases.append(('descend',) + leg(top_centre, np.array([centre[0], centre[1], float(T['descend_to_m'])])))
    return phases, centre


class Trajectory(Node):
    def __init__(self, cfg):
        super().__init__('trajectory')
        self.cfg = cfg
        self.n = cfg['drone']['name']
        self.st = None
        self.create_subscription(ControlState, f'/{self.n}/drone/control_state', lambda m: setattr(self, 'st', m), 10)
        self.pub_sp = self.create_publisher(Point, f'/{self.n}/drone/setpoint', 10)
        self.pub_v = self.create_publisher(Vector3, f'/{self.n}/drone/setpoint_velocity', 10)
        self.pub_a = self.create_publisher(Vector3, f'/{self.n}/drone/setpoint_accel', 10)
        self.pub_tgt = self.create_publisher(PointStamped, f'/swarm/{self.n}/target', 10)
        self.pub_phase = self.create_publisher(String, f'/{self.n}/trajectory/phase', 10)
        self.pub_plan = self.create_publisher(Path, f'/swarm/{self.n}/plan', 1)
        self.plan_msg = None
        self.create_timer(1.0, lambda: self.plan_msg is not None and self.pub_plan.publish(self.plan_msg))
        self.phases, self.t0, self.done = None, None, False
        self.create_timer(1.0 / float(cfg['trajectory']['rate_hz']), self.tick)
        self.get_logger().info(f'{self.n}: waiting for the controller to report FLYING')

    def tick(self):
        s = self.st
        if self.phases is None:
            if s is not None and s.state == FLYING and math.isfinite(s.est_x_m):
                self.phases, centre = plan(self.cfg, (s.est_x_m, s.est_y_m))
                self.t0 = time.time()
                total = sum(d for _, d, _ in self.phases)
                self.get_logger().info(f'{self.n}: plan from ({s.est_x_m:+.2f}, {s.est_y_m:+.2f}): circle centre '
                                       f'({centre[0]:+.2f}, {centre[1]:+.2f}), ' +
                                       ', '.join(f'{p} {d:.1f} s' for p, d, _ in self.phases) + f'; total {total:.0f} s')
                self.write_plan()
                self.make_path()
            return
        t = time.time() - self.t0
        v = acc = (0.0, 0.0, 0.0)
        for name, dur, f in self.phases:
            if t <= dur:
                x, y, h = f(t)
                a, b = max(0.0, t - 0.05), min(dur, t + 0.05)
                if b > a:
                    v = tuple((np.array(f(b)) - np.array(f(a))) / (b - a))
                if t - 0.1 >= 0.0 and t + 0.1 <= dur:
                    acc = tuple((np.array(f(t + 0.1)) - 2 * np.array(f(t)) + np.array(f(t - 0.1))) / 0.01)
                break
            t -= dur
        else:
            name, (x, y, h) = 'land', (0.0, 0.0, 0.0)
        self.pub_sp.publish(Point(x=float(x), y=float(y), z=float(h)))
        self.pub_v.publish(Vector3(x=float(v[0]), y=float(v[1]), z=float(v[2])))
        self.pub_a.publish(Vector3(x=float(acc[0]), y=float(acc[1]), z=float(acc[2])))
        m = PointStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.point = Point(x=float(x * 100), y=float(y * 100), z=float(h * 100))
        if name != 'land':
            self.pub_tgt.publish(m)
        self.pub_phase.publish(String(data=name))
        if name == 'land' and s is not None and s.state == DISARMED:
            self.get_logger().info(f'{self.n}: landed, trajectory done')
            self.done = True

    def make_path(self):
        m = Path()
        m.header.frame_id = 'swarm'
        for _, dur, fn in self.phases:
            for t in np.arange(0.0, dur, 0.1):
                x, y, h = fn(t)
                ps = PoseStamped()
                ps.header.frame_id = 'swarm'
                ps.pose.position = Point(x=float(x), y=float(-y), z=float(h))
                ps.pose.orientation.w = 1.0
                m.poses.append(ps)
        self.plan_msg = m
        self.pub_plan.publish(m)

    def write_plan(self):
        d = os.path.expanduser(self.cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, time.strftime('%Y%m%d_%H%M%S') + f'_{self.n}_plan.csv')
        with open(path, 'w') as f:
            f.write('t_s,phase,x_m,y_m,h_m\n')
            t0 = 0.0
            for name, dur, fn in self.phases:
                for t in np.arange(0.0, dur, 0.1):
                    x, y, h = fn(t)
                    f.write(f'{t0 + t:.2f},{name},{x:.4f},{y:.4f},{h:.4f}\n')
                t0 += dur
        self.get_logger().info(f'{self.n}: plan written to {path}')


def main():
    cfg = yaml.safe_load(open(sys.argv[1] if len(sys.argv) > 1 else
                              os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config.yaml')))
    rclpy.init()
    node = Trajectory(cfg)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
