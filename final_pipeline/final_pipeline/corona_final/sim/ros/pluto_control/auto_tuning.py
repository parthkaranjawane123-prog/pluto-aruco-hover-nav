#!/usr/bin/env python3
import json
import math
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Point
from std_srvs.srv import Trigger

from drona.msg import ControlState, PIDGains

try:
    from error_msg.msg import Error
    HAVE_ERROR_MSG = True
except Exception:
    HAVE_ERROR_MSG = False


HERE = os.path.dirname(os.path.realpath(__file__))

PHASES = ('kp', 'kd', 'ki')
AXIS_NAMES = ('x/pitch', 'y/roll', 'z/throttle')

GAIN_SCALE = 0.01
YAW_GAINS = (0.0, 0.0, 0.0)
GAIN_RESEND_S = 10.0

DEFAULTS = {
    'mode': 'identify',
    'gains_file': os.path.join(HERE, 'gain_limits.json'),
    'tuned_gains_file': os.path.join(HERE, 'tuned_gains.yaml'),
    'save_traces': True,
    'control_period': 0.025,
    'pose_timeout': 1.0,

    'test_climb_m': 1.0,
    'flight_climb_m': 1.0,
    'descend_rate_mps': 0.10,
    'hover_time': 10.0,
    'climb_timeout': 60.0,
    'stabilize_timeout': 40.0,
    'descend_timeout': 60.0,
    'max_alt_m': 2.0,
    'emergency_time': 12.0,
    'stage_gap': 5.0,

    'tol_pos_m': 0.02,
    'tol_vel_mps': 0.05,
    'tol_pos_z_m': 0.02,
    'tol_vel_z_mps': 0.05,
    'stable_hold': 1.0,

    'step_xy_m': 0.25,
    'step_z_m': 0.25,
    'step_time': 12.0,
    'settle_timeout': 30.0,
    'abort_xy_m': 0.8,
    'abort_z_m': 0.6,
    'settle_band_m': 0.02,
    'max_overshoot_kp': 0.30,
    'max_overshoot_kd': 0.25,
    'max_crossings': 4,
    'sse_max_noI': 0.08,
    'sse_max_I': 0.08,
    'final_retries': 3,
    'limit_lo_span': 0.6,
    'limit_hi_span': 1.3,

    'safe_kp': [250.0, 250.0, 400.0],
    'safe_ki': [10.0, 10.0, 80.0],
    'safe_kd': [130.0, 130.0, 300.0],
    'sweep_base': 'safe',

    'kp_xy': [150.0, 200.0, 250.0, 300.0],
    'kp_z': [250.0, 300.0, 400.0, 500.0, 600.0],
    'kd_xy': [80.0, 100.0, 130.0, 180.0, 250.0],
    'kd_z': [150.0, 200.0, 250.0, 300.0, 350.0],
    'ki_xy': [5.0, 10.0, 15.0, 20.0],
    'ki_z': [20.0, 40.0, 80.0, 120.0],

    'adaptive_start': 'selected',
}


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class StateTracker:

    def __init__(self):
        self.msg = None
        self.t = None
        self.buf = deque(maxlen=40)

    def clear(self):
        self.buf.clear()

    def add(self, t, msg):
        self.msg, self.t = msg, t
        if self.valid():
            self.buf.append(self.pos())

    def count(self):
        return len(self.buf)

    def fresh(self, now, timeout):
        return self.msg is not None and now - self.t <= timeout and self.msg.pose_age_s <= timeout

    def valid(self):
        return self.msg is not None and not any(math.isnan(v) for v in self.pos() + self.vel())

    def state(self):
        return self.msg.state if self.msg is not None else None

    def pos(self):
        m = self.msg
        return [m.est_x_m, m.est_y_m, m.est_h_m]

    def vel(self):
        m = self.msg
        return [m.vel_x_mps, m.vel_y_mps, m.vel_h_mps]

    def median(self):
        out = []
        for i in range(3):
            v = sorted(s[i] for s in self.buf)
            out.append(v[len(v) // 2])
        return out


class AdaptivePID:

    def __init__(self, limits, mode, log):
        self.log = log
        self.lim = limits
        if mode == 'original':
            self.kp = [limits['Kp_min'][0], limits['Kp_min'][1], limits['Kp_max'][2]]
            self.kd = list(limits['Kd_min'])
            self.ki = list(limits['Ki_min'])
        else:
            sel = limits['selected']
            self.kp, self.kd, self.ki = list(sel['Kp']), list(sel['Kd']), list(sel['Ki'])
        self.stage = 0
        self.r = 0
        self.hist = [deque(maxlen=54) for _ in range(3)]
        self.prior = [0.0, 0.0, 0.0]
        self.prev_t = None
        self.prev_ki_t = None
        self.clamp_all()

    def gains(self):
        return (list(self.kp), list(self.ki), list(self.kd))

    def clamp_all(self):
        for i in range(3):
            self.kp[i] = clamp(self.kp[i], self.lim['Kp_min'][i], self.lim['Kp_max'][i])
            self.kd[i] = clamp(self.kd[i], self.lim['Kd_min'][i], self.lim['Kd_max'][i])
            self.ki[i] = clamp(self.ki[i], self.lim['Ki_min'][i], self.lim['Ki_max'][i])

    def update(self, err, now):
        for i in range(3):
            self.hist[i].append(err[i])
        if self.stage >= 3:
            return
        if self.prev_t is None:
            self.prev_t = now
            self.prev_ki_t = now
            return
        dt = now - self.prev_t
        if dt <= 0.030:
            return
        self.prev_t = now
        rng = [max(h) - min(h) for h in self.hist]

        if self.stage == 0:
            big_xy = [abs(err[0]) > 1.8, abs(err[1]) > 1.8]
            big_z = abs(err[2]) > 0.3
            if any(big_xy) or big_z:
                self.r = 0
                for i in (0, 1):
                    if big_xy[i]:
                        if big_xy[1 - i]:
                            self.kp[i] -= (abs(err[i]) - abs(self.prior[i])) / (dt * 100)
                        else:
                            self.kp[i] += 0.1
                        self.prior[i] = err[i]
                if big_z:
                    self.kp[2] -= (err[2] - self.prior[2]) / (dt * 100)
                    self.prior[2] = err[2]
            else:
                self.r += 1
                if self.r == 10:
                    self.r = 0
                    self.stage = 1
                    self.log('Adaptive: Kp tuned')

        elif self.stage == 1:
            big = [rng[0] > 1.0, rng[1] > 1.0, rng[2] > 0.4]
            if not any(big):
                self.r += 1
                if self.r == 50:
                    self.r = 0
                    self.stage = 2
                    self.prev_ki_t = now
                    self.log('Adaptive: Kd tuned')
            else:
                self.r = 0
                coef = 100 if (big[0] and big[1]) else 150
                for i in range(3):
                    if big[i]:
                        self.kd[i] += abs(err[i] - self.prior[i]) / (dt * coef)
                        self.prior[i] = err[i]

        elif self.stage == 2:
            if now - self.prev_ki_t >= 1.0:
                big = [abs(e) > 0.3 for e in err]
                if any(big):
                    self.r = 0
                    for i in range(3):
                        if big[i]:
                            self.ki[i] += 0.25
                else:
                    self.r += 1
                    if self.r == 10:
                        self.stage = 3
                        self.log('Adaptive: tuning complete, gains frozen')
                coef = 100 if (rng[0] > 1.0 and rng[1] > 1.0) else 150
                for i in (0, 1):
                    step = abs(err[i] - self.prior[i]) / (dt * coef)
                    if 1.0 < rng[i] <= 2.0:
                        self.kd[i] += step
                        self.prior[i] = err[i]
                    elif rng[i] > 2.0:
                        self.kd[i] -= step
                        self.prior[i] = err[i]
                if rng[2] > 0.4:
                    self.kd[2] += abs(err[2] - self.prior[2]) / (dt * coef)
                    self.prior[2] = err[2]
                self.prev_ki_t = now

        self.clamp_all()


def step_metrics(ts, es, vs, s, band):
    n = len(es)
    absS = abs(s)
    sg = 1.0 if s > 0 else -1.0
    if n < 5:
        return dict(overshoot=0.0, crossings=0, settle_time=None, sse=1.0, vmax=0.0,
                    growth=False, settled=False, n=n)
    overshoot = max(0.0, max(-e * sg for e in es)) / absS

    h = max(0.1 * absS, band)
    state, crossings = 1, 0
    for e in es:
        r = e * sg
        if r > h:
            ns = 1
        elif r < -h:
            ns = -1
        else:
            continue
        if ns != state:
            crossings += 1
            state = ns

    last_out = -1
    for k, e in enumerate(es):
        if abs(e) > band:
            last_out = k
    settled = last_out < n - 1
    settle_time = (ts[last_out + 1] if last_out >= 0 else 0.0) if settled else None

    tail = es[int(0.75 * n):]
    sse = (sum(abs(e) for e in tail) / len(tail)) / absS

    t3 = n // 3
    amp = lambda seg: (max(seg) - min(seg)) if seg else 0.0
    a2, a3 = amp(es[t3:2 * t3]), amp(es[2 * t3:])
    growth = a3 > 1.3 * a2 and a3 > max(0.3 * absS, 2.0 * band)

    vmax = max(abs(v) for v in vs)
    return dict(overshoot=overshoot, crossings=crossings, settle_time=settle_time, sse=sse,
                vmax=vmax, growth=growth, settled=settled, n=n)


class AutoTuning(Node):
    def __init__(self):
        super().__init__('auto_tuning')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in DEFAULTS}
        self.U = 1.0

        mode = self.p['mode']
        if mode not in ('identify', 'fly', 'both', 'apply'):
            raise ValueError("mode must be identify, fly, both or apply")
        self.plan = {'identify': ['identify'], 'fly': ['fly'], 'both': ['identify', 'fly'],
                     'apply': ['apply']}[mode]
        self.plan_idx = 0
        self.stage = None

        self.safe = (list(self.p['safe_kp']), list(self.p['safe_ki']), list(self.p['safe_kd']))
        self.cands = {
            'kp': [self.p['kp_xy'], self.p['kp_xy'], self.p['kp_z']],
            'kd': [self.p['kd_xy'], self.p['kd_xy'], self.p['kd_z']],
            'ki': [self.p['ki_xy'], self.p['ki_xy'], self.p['ki_z']],
        }

        self.tracker = StateTracker()
        self.adaptive = None
        self.limits = None
        self.err = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.home = [0.0, 0.0, 0.0]
        self.center = [0.0, 0.0, 0.0]
        self.sp = [0.0, 0.0, 0.0]
        self.failed = False
        self.finished = False
        self.in_air = False
        self.state = 'WAIT_POSE'
        self.t_state = time.time()
        self.stable_t0 = None
        self.last_tick = None
        self.last_log = {}
        self.desc_sp = None
        self.srv_future = None
        self.last_sp = None
        self.last_gains = None
        self.last_gains_t = 0.0
        self.start_wall = time.time()

        self.id_ph_idx = 0
        self.sel = {'kp': list(self.safe[0]), 'kd': [0.0] * 3, 'ki': [0.0] * 3}
        self.id_results = {}
        self.id_lim = {}
        self.traces = []
        self.id_attempt = 0
        self.id_complete = False

        self.sp_pub = self.create_publisher(Point, 'drone/setpoint', 10)
        self.gains_pub = self.create_publisher(PIDGains, 'drone/pid_gains', 10)
        self.arm_cli = self.create_client(Trigger, 'drone/arm')
        self.disarm_cli = self.create_client(Trigger, 'drone/disarm')
        self.pos_error_pub = self.create_publisher(Error, '/pos_error', 10) if HAVE_ERROR_MSG else None
        self.create_subscription(ControlState, 'drone/control_state', self.state_cb, 10)

        self.timer = self.create_timer(float(self.p['control_period']), self.tick)
        self.get_logger().info(f"Plan: {self.plan}. Waiting for /drone/control_state (is control_sim.py running?)")
        self.begin_stage()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def info(self, msg):
        self.get_logger().info(msg)

    def log_every(self, key, msg, period=1.0):
        t = time.time()
        if t - self.last_log.get(key, 0.0) >= period:
            self.last_log[key] = t
            self.info(msg)

    def set_state(self, name):
        self.state = name
        self.t_state = self.now()
        self.stable_t0 = None
        self.desc_sp = None
        self.srv_future = None

    def state_cb(self, msg):
        self.tracker.add(self.now(), msg)

    def send_setpoint(self, sp):
        if self.last_sp is not None and all(abs(a - b) < 1e-4 for a, b in zip(sp, self.last_sp)):
            return
        self.sp_pub.publish(Point(x=float(sp[0]), y=float(sp[1]), z=float(sp[2])))
        self.last_sp = list(sp)

    def send_land(self):
        self.sp_pub.publish(Point(x=0.0, y=0.0, z=0.0))
        self.last_sp = None

    def send_gains(self, gains, force=False):
        kp, ki, kd = gains
        g = tuple(round(v * GAIN_SCALE, 6) for a in range(3) for v in (kp[a], ki[a], kd[a]))
        now = self.now()
        if not force and g == self.last_gains and now - self.last_gains_t < GAIN_RESEND_S:
            return
        m = PIDGains()
        m.header.stamp = self.get_clock().now().to_msg()
        m.source = PIDGains.SOURCE_AUTO_TUNING
        m.kp_x, m.ki_x, m.kd_x, m.kp_y, m.ki_y, m.kd_y, m.kp_z, m.ki_z, m.kd_z = g
        m.kp_yaw, m.ki_yaw, m.kd_yaw = YAW_GAINS
        self.gains_pub.publish(m)
        self.last_gains, self.last_gains_t = g, now

    def call(self, client, what):
        if not client.service_is_ready():
            self.log_every('srv', f'Waiting for /drone/{what} service (control_sim.py) ...', 2.0)
            return None
        return client.call_async(Trigger.Request())

    def control(self, sp, gains, dt):
        self.send_gains(gains)
        self.send_setpoint(sp)
        pos = self.tracker.pos()
        err = [sp[i] - pos[i] for i in range(3)]
        vel = self.tracker.vel()
        if self.pos_error_pub is not None:
            m = Error()
            m.roll_error = float(err[1])
            m.pitch_error = float(err[0])
            m.throttle_error = float(err[2])
            self.pos_error_pub.publish(m)
        self.err, self.vel = err, vel
        return err

    def z_scale(self, a):
        return self.p['tol_pos_z_m'] / self.p['tol_pos_m'] if a == 2 else 1.0

    def stable_for(self, err, vel, now, hold):
        tp = [self.p['tol_pos_m'] * self.U] * 2 + [self.p['tol_pos_z_m'] * self.U]
        tv = [self.p['tol_vel_mps'] * self.U] * 2 + [self.p['tol_vel_z_mps'] * self.U]
        ok = all(abs(err[a]) <= tp[a] and abs(vel[a]) <= tv[a] for a in range(3))
        if ok:
            if self.stable_t0 is None:
                self.stable_t0 = now
            return now - self.stable_t0 >= hold
        self.stable_t0 = None
        return False

    def stage_gains(self):
        if self.stage == 'fly' and self.adaptive is not None:
            return self.adaptive.gains()
        return self.safe

    def abort_limits(self):
        a = self.p['abort_xy_m'] * self.U
        return [a, a, self.p['abort_z_m'] * self.U]

    def begin_stage(self):
        self.stage = self.plan[self.plan_idx]
        self.info(f'=== Stage: {self.stage} ===')
        if self.stage in ('fly', 'apply'):
            try:
                self.limits = self.load_limits()
                self.adaptive = AdaptivePID(self.limits, self.p['adaptive_start'], self.info)
                self.info(f"Loaded gain limits from {self.p['gains_file']}")
            except Exception as e:
                self.get_logger().error(f'Cannot load gain limits: {e}')
                self.failed = True
                self.finish()
                return
        self.tracker.clear()
        self.in_air = False
        self.set_state('APPLY' if self.stage == 'apply' else 'WAIT_POSE')

    def final_gains(self):
        if self.failed:
            return None
        if self.stage == 'identify' and self.id_complete:
            return (list(self.sel['kp']), list(self.sel['ki']), list(self.sel['kd']))
        if self.stage == 'apply':
            sel = self.limits['selected']
            return (list(sel['Kp']), list(sel['Ki']), list(sel['Kd']))
        if self.stage == 'fly' and self.adaptive is not None:
            return self.adaptive.gains()
        return None

    def finish(self):
        g = self.final_gains()
        if g is not None:
            for _ in range(3):
                self.send_gains(g, force=True)
                time.sleep(0.1)
            kp, ki, kd = g
            self.info('control_sim.py now uses (its units, per cm): ' + '  '.join(
                f'{AXIS_NAMES[a]} Kp={kp[a] * GAIN_SCALE:.4g} Ki={ki[a] * GAIN_SCALE:.4g} Kd={kd[a] * GAIN_SCALE:.4g}'
                for a in range(3)))
        self.set_state('FAILED' if self.failed else 'DONE')
        self.finished = True
        try:
            self.timer.cancel()
        except Exception:
            pass
        self.info('Finished with errors.' if self.failed else 'All stages finished.')

    def begin_emergency(self, reason):
        if self.state in ('EMERGENCY', 'LAND', 'DISARM', 'DONE', 'FAILED'):
            return
        self.get_logger().error(f'EMERGENCY: {reason}')
        self.failed = True
        if self.stage == 'identify' and not self.id_complete and self.id_results:
            self.save_limits(partial=True)
        self.send_land()
        self.set_state('EMERGENCY')

    def tick(self):
        try:
            now = self.now()
            dt = 0.025 if self.last_tick is None else clamp(now - self.last_tick, 0.005, 0.1)
            self.last_tick = now
            if self.finished:
                return
            airborne = self.state in ('CLIMB', 'ID', 'STABILIZE', 'HOVER', 'DESCEND')
            if airborne:
                if not self.tracker.fresh(now, self.p['pose_timeout']) or not self.tracker.valid():
                    self.begin_emergency('pose lost (no fresh /drone/control_state)')
                    return
                cs = self.tracker.state()
                if cs in (ControlState.LANDING, ControlState.DISARMED):
                    self.begin_emergency('control_sim.py stopped flying (landing / disarmed)')
                    return
                if self.tracker.pos()[2] > self.home[2] + self.p['max_alt_m'] * self.U:
                    self.begin_emergency('altitude limit exceeded')
                    return
            getattr(self, 'st_' + self.state.lower())(now, dt)
        except Exception as e:
            self.get_logger().error(f'Exception in tick: {e!r}')
            if self.state not in ('EMERGENCY', 'LAND', 'DISARM', 'FAILED', 'DONE'):
                self.begin_emergency('exception in control loop')

    def st_apply(self, now, dt):
        self.finish()

    def st_wait_pose(self, now, dt):
        if not self.tracker.fresh(now, 0.5):
            self.log_every('wp', 'Waiting for /drone/control_state with a fresh camera pose ...', 2.0)
            return
        if self.tracker.state() != ControlState.DISARMED:
            self.log_every('wp', 'control_sim.py is not DISARMED - land / disarm it first.', 2.0)
            return
        self.info('Pluto is about to be ARMED. Stay clear of the drone.')
        self.set_state('ARMING')

    def st_arming(self, now, dt):
        if self.srv_future is None:
            self.srv_future = self.call(self.arm_cli, 'arm')
            return
        if not self.srv_future.done():
            return
        res = self.srv_future.result()
        if not res.success:
            self.get_logger().warn(f'Arm refused: {res.message}. Retrying.')
            self.set_state('WAIT_POSE')
            return
        self.info(res.message)
        self.tracker.clear()
        self.set_state('HOME')

    def st_home(self, now, dt):
        if self.tracker.count() < 10:
            return
        self.home = self.tracker.median()
        climb = self.p['test_climb_m'] if self.stage == 'identify' else self.p['flight_climb_m']
        self.center = [self.home[0], self.home[1], self.home[2] + climb * self.U]
        self.send_gains(self.stage_gains(), force=True)
        self.in_air = True
        self.info(f'Home (ground) position: {[round(h, 3) for h in self.home]}. '
                  f'Taking off / climbing {climb} m (target height = {self.center[2]:.3f}).')
        self.set_state('CLIMB')

    def st_climb(self, now, dt):
        t = now - self.t_state
        self.sp = list(self.center)
        err = self.control(self.sp, self.stage_gains(), dt)
        self.log_every('climb', f'Climbing: z err {err[2]:.3f}', 1.0)
        if self.tracker.state() == ControlState.FLYING and self.stable_for(err, self.vel, now, self.p['stable_hold']):
            self.info('Reached target altitude.')
            if self.stage == 'identify':
                self.id_init()
                self.set_state('ID')
            else:
                self.set_state('STABILIZE')
        elif t > self.p['climb_timeout']:
            self.begin_emergency('climb timeout')

    def st_stabilize(self, now, dt):
        self.sp = list(self.center)
        err = self.control(self.sp, self.adaptive.gains(), dt)
        self.adaptive.update(err, now)
        self.log_every('stab', f'Stabilizing (adaptive stage {self.adaptive.stage}) err={[round(e, 3) for e in err]} '
                               f'Kp={[round(k, 2) for k in self.adaptive.kp]}', 1.0)
        self.check_hard_abort(err)
        if self.stable_for(err, self.vel, now, self.p['stable_hold']):
            self.info(f"Position and velocity stable -> hover timer started ({self.p['hover_time']} s).")
            self.set_state('HOVER')
        elif now - self.t_state > self.p['stabilize_timeout']:
            self.get_logger().warn('Could not reach stable hover in time; descending.')
            self.set_state('DESCEND')

    def st_hover(self, now, dt):
        self.sp = list(self.center)
        err = self.control(self.sp, self.adaptive.gains(), dt)
        self.adaptive.update(err, now)
        self.check_hard_abort(err)
        t = now - self.t_state
        self.log_every('hover', f'Hovering {t:.1f}/{self.p["hover_time"]} s  err={[round(e, 3) for e in err]}', 2.0)
        if t >= self.p['hover_time']:
            self.info('Hover complete. Descending gradually.')
            self.set_state('DESCEND')

    def check_hard_abort(self, err):
        ab = self.abort_limits()
        if any(abs(err[i]) > 1.5 * ab[i] for i in range(3)):
            self.begin_emergency(f'position error too large {[round(e, 3) for e in err]}')

    def st_descend(self, now, dt):
        pos = self.tracker.pos()
        if self.desc_sp is None:
            self.desc_sp = [self.center[0], self.center[1], pos[2]]
        floor_z = self.home[2] + 0.1 * self.U
        self.desc_sp[2] = max(floor_z, self.desc_sp[2] - self.p['descend_rate_mps'] * self.U * dt)
        self.sp = list(self.desc_sp)
        if self.last_sp is None or abs(self.last_sp[2] - self.sp[2]) >= 0.02 or self.sp[2] <= floor_z:
            self.control(self.sp, self.stage_gains(), dt)
        self.log_every('desc', f'Descending: height={pos[2]:.3f} (ground {self.home[2]:.3f})', 1.0)
        if self.sp[2] <= floor_z and pos[2] <= floor_z + 0.05:
            self.info('Near the ground. Landing.')
            self.send_land()
            self.set_state('LAND')
        elif now - self.t_state > self.p['descend_timeout']:
            self.begin_emergency('descend timeout')

    def st_land(self, now, dt):
        if self.tracker.state() == ControlState.DISARMED:
            self.set_state('DISARM')
        elif now - self.t_state > self.p['emergency_time']:
            self.get_logger().warn('Landing took too long - disarming.')
            self.set_state('DISARM')

    def st_emergency(self, now, dt):
        self.st_land(now, dt)

    def st_disarm(self, now, dt):
        t = now - self.t_state
        if self.tracker.state() != ControlState.DISARMED:
            if self.srv_future is None:
                self.srv_future = self.call(self.disarm_cli, 'disarm')
            if t < 3.0:
                return
        elif t < 1.0:
            return
        self.in_air = False
        self.info('Disarmed.')
        if self.failed:
            self.finish()
        elif self.plan_idx + 1 < len(self.plan):
            self.finish_gains_between_stages()
            self.plan_idx += 1
            self.set_state('GAP')
        else:
            self.finish()

    def finish_gains_between_stages(self):
        g = self.final_gains()
        if g is not None:
            self.send_gains(g, force=True)

    def st_gap(self, now, dt):
        if now - self.t_state >= self.p['stage_gap']:
            self.begin_stage()

    def st_done(self, now, dt):
        pass

    def st_failed(self, now, dt):
        pass

    def id_ph(self):
        return PHASES[self.id_ph_idx] if self.id_ph_idx < 3 else 'final'

    def id_init(self):
        self.id_ph_idx = 0
        self.id_results = {ph: [[] for _ in range(3)] for ph in PHASES}
        self.id_results['final'] = [[] for _ in range(3)]
        self.id_lim = {ph: ([0.0] * 3, [0.0] * 3) for ph in PHASES}
        self.id_start_phase()

    def id_start_phase(self):
        ph = self.id_ph()
        self.id_round = 0
        self.id_active = [True] * 3
        self.id_cands = [[0.0]] * 3 if ph == 'final' else self.cands[ph]
        self.id_sub = 'settle'
        self.t_sub = self.now()
        self.stable_t0 = None
        self.info(f'--- Identification phase: {ph.upper()} ---')

    def id_test_gains(self):
        ph = self.id_ph()
        kp, ki, kd = [], [], []
        for a in range(3):
            if self.id_tested[a]:
                v = self.id_values[a]
                base_ki, base_kd = ((self.safe[1][a], self.safe[2][a]) if self.p['sweep_base'] == 'safe'
                                    else (0.0, 0.0))
                if ph == 'kp':
                    g = (v, base_ki, base_kd)
                elif ph == 'kd':
                    g = (self.sel['kp'][a], base_ki, v)
                elif ph == 'ki':
                    g = (self.sel['kp'][a], v, self.sel['kd'][a])
                else:
                    g = (self.sel['kp'][a], self.sel['ki'][a], self.sel['kd'][a])
            else:
                g = (self.safe[0][a], self.safe[1][a], self.safe[2][a])
            kp.append(g[0]); ki.append(g[1]); kd.append(g[2])
        return (kp, ki, kd)

    def st_id(self, now, dt):
        if self.id_sub == 'settle':
            self.sp = list(self.center)
            err = self.control(self.sp, self.safe, dt)
            self.check_hard_abort(err)
            if self.stable_for(err, self.vel, now, self.p['stable_hold']):
                self.id_begin_step(now)
            elif now - self.t_sub > self.p['settle_timeout']:
                self.begin_emergency('could not re-settle between tests')
        else:
            t = now - self.t_sub
            sp = [self.center[i] + self.id_offsets[i] for i in range(3)]
            self.sp = sp
            err = self.control(sp, self.id_test_gains(), dt)
            self.id_samples.append((t, list(err), list(self.vel)))
            ab = self.abort_limits()
            for a in range(3):
                if self.id_tested[a] and abs(err[a]) > ab[a]:
                    self.id_flag[a] = True
                elif not self.id_tested[a] and abs(err[a]) > 1.5 * ab[a]:
                    self.begin_emergency(f'untested axis {AXIS_NAMES[a]} drifted off')
                    return
            if any(self.id_flag) or t >= self.p['step_time']:
                self.id_finish_step(now)

    def id_begin_step(self, now):
        r = self.id_round
        self.id_tested = [False] * 3
        self.id_values = [0.0] * 3
        for a in range(3):
            if self.id_active[a] and r < len(self.id_cands[a]):
                self.id_tested[a] = True
                self.id_values[a] = self.id_cands[a][r]
        if not any(self.id_tested):
            self.id_finish_phase()
            return
        self.id_offsets = [
            self.p['step_xy_m'] * self.U if self.id_tested[0] else 0.0,
            self.p['step_xy_m'] * self.U if self.id_tested[1] else 0.0,
            self.p['step_z_m'] * self.U if self.id_tested[2] else 0.0,
        ]
        self.id_samples = []
        self.id_flag = [False] * 3
        self.id_sub = 'step'
        self.t_sub = now
        txt = ', '.join(f'{AXIS_NAMES[a]}={self.id_values[a]}' for a in range(3) if self.id_tested[a])
        self.info(f'[{self.id_ph()}] round {r + 1}: testing {txt}')

    def classify(self, m, aborted, ph, a):
        if aborted or m['growth']:
            return 'unstable'
        if m['crossings'] > self.p['max_crossings']:
            return 'oscillatory'
        os_lim = self.p['max_overshoot_kp'] if ph == 'kp' else self.p['max_overshoot_kd']
        if m['overshoot'] > os_lim * self.z_scale(a):
            return 'overshoot'
        if not m['settled']:
            return 'sluggish'
        sse_lim = self.p['sse_max_noI'] if ph in ('kp', 'kd') else self.p['sse_max_I']
        if m['sse'] > sse_lim * self.z_scale(a):
            return 'offset'
        return 'ok'

    def id_finish_step(self, now):
        ph = self.id_ph()
        T = self.p['step_time']
        samples = self.id_samples
        ts = [s[0] for s in samples]
        for a in range(3):
            if not self.id_tested[a]:
                continue
            es = [s[1][a] for s in samples]
            vs = [s[2][a] for s in samples]
            s = self.id_offsets[a]
            band = self.p['settle_band_m'] * self.U * self.z_scale(a)
            m = step_metrics(ts, es, vs, s, band)
            reason = self.classify(m, self.id_flag[a], ph, a)
            st = m['settle_time'] if m['settle_time'] is not None else T
            score = st / T + 2.0 * m['overshoot'] + 0.5 * m['crossings'] + 3.0 * m['sse'] + (5.0 if reason == 'unstable' else 0.0)
            res = dict(value=self.id_values[a], ok=(reason == 'ok'), reason=reason, score=score,
                       metrics={k: (round(v, 4) if isinstance(v, float) else v) for k, v in m.items()})
            self.id_results[ph][a].append(res)
            self.info(f'    {AXIS_NAMES[a]:<11} {ph}={self.id_values[a]:<7} -> {reason:<11} '
                      f"OS={m['overshoot']:.2f} cross={m['crossings']} Ts={m['settle_time']} sse={m['sse']:.2f} vmax={m['vmax']:.2f}")
            if self.p['save_traces']:
                self.traces.append(dict(phase=ph, axis=AXIS_NAMES[a], value=self.id_values[a], step=s,
                                        t=[round(x, 3) for x in ts[::2]],
                                        err=[round(x, 4) for x in es[::2]],
                                        vel=[round(x, 4) for x in vs[::2]]))

        if ph == 'final':
            self.id_final_done()
            return

        for a in range(3):
            if self.id_tested[a]:
                last = self.id_results[ph][a][-1]
                if last['reason'] in ('unstable', 'oscillatory', 'overshoot'):
                    self.id_active[a] = False
        self.id_round += 1
        for a in range(3):
            if self.id_round >= len(self.id_cands[a]):
                self.id_active[a] = False
        if not any(self.id_active):
            self.id_finish_phase()
        else:
            self.id_sub = 'settle'
            self.t_sub = now
            self.stable_t0 = None

    def id_finish_phase(self):
        ph = self.id_ph()
        for a in range(3):
            oks = [r for r in self.id_results[ph][a] if r['ok']]
            if oks:
                best = min(oks, key=lambda r: (r['score'], r['value']))
                self.sel[ph][a] = best['value']
                self.id_lim[ph][0][a] = min(r['value'] for r in oks)
                self.id_lim[ph][1][a] = max(r['value'] for r in oks)
                self.info(f'  {ph.upper()} {AXIS_NAMES[a]}: selected {best["value"]}  '
                          f'acceptable range [{self.id_lim[ph][0][a]}, {self.id_lim[ph][1][a]}]')
            else:
                if ph == 'kp':
                    self.get_logger().error(f'No acceptable Kp for {AXIS_NAMES[a]}. Check safe gains / candidate grid.')
                    self.begin_emergency(f'Kp identification failed on {AXIS_NAMES[a]}')
                    return
                fallback = self.cands[ph][a][0]
                self.sel[ph][a] = fallback
                self.id_lim[ph][0][a] = fallback
                self.id_lim[ph][1][a] = fallback
                self.get_logger().warn(f'No acceptable {ph.upper()} for {AXIS_NAMES[a]}; using {fallback}.')
        self.id_ph_idx += 1
        self.id_start_phase()

    def id_final_done(self):
        failed = [a for a in range(3) if self.id_tested[a] and not self.id_results['final'][a][-1]['ok']]
        if not failed:
            self.id_complete = True
            self.compute_limits()
            self.save_limits(partial=False)
            self.save_tuned_gains()
            self.info('Identification complete. Landing.')
            self.set_state('DESCEND')
            return
        self.id_attempt += 1
        if self.id_attempt > self.p['final_retries']:
            self.begin_emergency('final validation failed after back-off attempts')
            return
        for a in failed:
            self.sel['kp'][a] *= 0.9
            self.sel['kd'][a] *= 0.9
            self.sel['ki'][a] *= 0.8
        self.get_logger().warn(f'Validation failed on {[AXIS_NAMES[a] for a in failed]}; backing off gains (attempt {self.id_attempt}).')
        self.id_round = 0
        self.id_sub = 'settle'
        self.t_sub = self.now()
        self.stable_t0 = None

    def compute_limits(self):
        lo_s, hi_s = self.p['limit_lo_span'], self.p['limit_hi_span']
        self.final_limits = {}
        for ph in PHASES:
            lo, hi = [], []
            for a in range(3):
                s = self.sel[ph][a]
                acc_lo, acc_hi = self.id_lim[ph][0][a], self.id_lim[ph][1][a]
                l = max(acc_lo, s * lo_s)
                h = acc_hi if s == 0 else min(acc_hi, s * hi_s)
                l, h = min(l, s), max(h, s)
                lo.append(round(l, 4))
                hi.append(round(h, 4))
            self.final_limits[ph] = (lo, hi)

    def save_limits(self, partial):
        path = self.p['gains_file']
        data = {
            'version': 1,
            'created': time.strftime('%Y-%m-%d %H:%M:%S'),
            'complete': bool(not partial),
            'units_per_metre': self.U,
            'gain_units': 'RC us per metre (control_sim.py value = this x 0.01)',
            'axes': list(AXIS_NAMES),
            'selected': {'Kp': [round(x, 4) for x in self.sel['kp']],
                         'Kd': [round(x, 4) for x in self.sel['kd']],
                         'Ki': [round(x, 4) for x in self.sel['ki']]},
            'results': self.id_results,
        }
        if not partial:
            fl = self.final_limits
            data.update({'Kp_min': fl['kp'][0], 'Kp_max': fl['kp'][1],
                         'Kd_min': fl['kd'][0], 'Kd_max': fl['kd'][1],
                         'Ki_min': fl['ki'][0], 'Ki_max': fl['ki'][1]})
        try:
            tmp = path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(data, f, indent=2)
            os.replace(tmp, path)
            self.info(f'Saved {"PARTIAL " if partial else ""}gain data to {os.path.abspath(path)}')
            if self.p['save_traces'] and self.traces:
                tpath = os.path.splitext(path)[0] + '_traces.json'
                with open(tpath, 'w') as f:
                    json.dump(self.traces, f)
                self.info(f'Saved response traces to {os.path.abspath(tpath)}')
        except Exception as e:
            self.get_logger().error(f'Could not save {path}: {e}')

    def save_tuned_gains(self):
        path = self.p['tuned_gains_file']
        kp, ki, kd = self.sel['kp'], self.sel['ki'], self.sel['kd']
        lines = [f"# written by auto_tuning.py {time.strftime('%Y-%m-%d %H:%M:%S')}",
                 '# units: control_sim.py (RC us per cm, per cm*s, per cm/s). Edit by hand if you like.']
        for a, name in enumerate(('x', 'y', 'z')):
            lines.append(f'{name}:   {{kp: {kp[a] * GAIN_SCALE:.6g}, ki: {ki[a] * GAIN_SCALE:.6g}, kd: {kd[a] * GAIN_SCALE:.6g}}}')
        lines.append(f'yaw: {{kp: {YAW_GAINS[0]:g}, ki: {YAW_GAINS[1]:g}, kd: {YAW_GAINS[2]:g}}}')
        try:
            with open(path, 'w') as f:
                f.write('\n'.join(lines) + '\n')
            self.info(f'Saved tuned gains for control_sim.py to {path}')
        except Exception as e:
            self.get_logger().error(f'Could not save {path}: {e}')

    def load_limits(self):
        with open(self.p['gains_file']) as f:
            d = json.load(f)
        if not d.get('complete', False):
            raise ValueError('gain file is marked incomplete (identification did not finish)')
        for k in ('Kp_min', 'Kp_max', 'Kd_min', 'Kd_max', 'Ki_min', 'Ki_max'):
            if k not in d or len(d[k]) != 3:
                raise ValueError(f'missing/invalid key {k}')
        if abs(float(d.get('units_per_metre', self.U)) - self.U) > 1e-9:
            self.get_logger().warn('units_per_metre differs from the value used during identification.')
        return d

    def safe_shutdown(self):
        if not self.in_air or self.state in ('DISARM', 'DONE', 'FAILED'):
            return
        self.get_logger().warn('Shutdown while flying: control_sim.py will land and disarm.')
        for _ in range(3):
            self.send_land()
            time.sleep(0.1)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutoTuning()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt.')
        try:
            node.safe_shutdown()
        except Exception:
            pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
