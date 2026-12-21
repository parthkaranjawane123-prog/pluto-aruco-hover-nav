#!/usr/bin/env python3
import collections
import json
import math
import os
import signal
import statistics
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseArray, TwistStamped, Vector3

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from altlaw import AltLaw
from lqr import AxisLQR
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32MultiArray, Float64, Int16, Int16MultiArray, String

from drona.msg import ControlState

DISARMED, ARMED, FLYING, LANDING = 0, 1, 3, 4


def floor_rotation(n):
    n = np.array(n, float) / np.linalg.norm(n)
    zw = -n
    xw = np.array([1.0, 0.0, 0.0]) - zw[0] * zw
    xw /= np.linalg.norm(xw)
    yw = np.cross(zw, xw)
    return np.vstack([xw, yw, zw])


def load_gains(path):
    path = os.path.expanduser(path)
    if not os.path.isabs(path):
        path = os.path.join(os.path.dirname(os.path.realpath(__file__)), path)
    if path.endswith('.json'):
        j = json.load(open(path))
        return np.array(j['Kp'], float), np.array(j['Kd'], float), np.array(j['Ki'], float)
    rows = [[float(v) for v in l.split()] for l in open(path) if l.split()]
    if len(rows) != 6:
        raise ValueError(f'{path}: expected 6 rows (Kp min/max, Kd min/max, Ki min/max)')
    rows = np.array(rows)
    if not np.allclose(rows[0::2], rows[1::2]):
        raise ValueError(f'{path} is a tuning RANGE (min != max), not tuned gains')
    return rows[0], rows[2], rows[4]


class Controller(Node):
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def __init__(self, cfg):
        super().__init__('controller')
        self.cfg = cfg
        d, c = cfg['drone'], cfg['controller']
        self.n = d['name']
        self.yaw_ref = None if str(d['yaw_ref_deg']) == 'takeoff' else float(d['yaw_ref_deg'])
        self.Kp, self.Kd, self.Ki = load_gains(cfg['gains'])
        self.lim = np.array([c['out_limit_xy'], c['out_limit_xy'], c['out_limit_z']], float)
        self.dt_ctrl = 1.0 / float(c['rate_hz'])
        ns = f'/{self.n}'
        self.pose = None
        self.zs = []
        self.yaw = None
        self.vel = (0.0, 0.0, 0.0)
        self.sp = None
        self.create_subscription(PoseArray, f'{ns}/whycon/poses', self.on_pose, 10)
        self.create_subscription(Float64, f'{ns}/tag/yaw', lambda m: setattr(self, 'yaw', (self.now_s(), m.data)), 10)
        self.create_subscription(TwistStamped, f'{ns}/velocity',
                                 lambda m: setattr(self, 'vel', (m.twist.linear.x, m.twist.linear.y, m.twist.linear.z)), 10)
        self.create_subscription(Point, f'{ns}/drone/setpoint', self.on_setpoint, 10)
        self.arm_requested = False
        if self.cfg['controller'].get('arm_service', False):
            from std_srvs.srv import Trigger
            def srv_arm(req, res):
                self.arm_requested = True
                res.success, res.message = True, f'{self.n}: arming as soon as the floor height is known'
                self.get_logger().info(f'{self.n}: drone/arm called')
                return res
            self.create_service(Trigger, f'{ns}/drone/arm', srv_arm)

            def srv_cutoff(req, res):
                if self.state != 'DISARMED':
                    self.go('DISARMED', 'GCS cutoff')
                res.success, res.message = True, f'{self.n}: disarmed'
                return res
            self.create_service(Trigger, f'{ns}/drone/cutoff', srv_cutoff)
        self.sp_v = None
        self.create_subscription(Vector3, f'{ns}/drone/setpoint_velocity',
                                 lambda m: setattr(self, 'sp_v', (self.now_s(), m.x, m.y, m.z)), 10)
        self.sp_a = None
        self.aux3, self.direct_on, self.zI, self.motor_mean = 1500, False, 0.0, None
        self.zh = collections.deque(maxlen=20)
        self.motor_t = None
        self.create_subscription(Int16MultiArray, f'{ns}/drone/motors', self.on_motors, 10)
        self.create_subscription(Vector3, f'{ns}/drone/setpoint_accel',
                                 lambda m: setattr(self, 'sp_a', (self.now_s(), m.x, m.y, m.z)), 10)
        self.ff_acc_xy = float(c.get('ff_acc_xy', 0.0))
        self.xy_law = str(c.get('xy_law', 'pid'))
        self.xy_law_by_phase = dict(c.get('xy_law_by_phase') or {})
        L = dict(c.get('lqr') or {})
        self.lqr = None
        if self.xy_law == 'lqr' or 'lqr' in self.xy_law_by_phase.values():
            mk = lambda: AxisLQR(1.0 / float(c['rate_hz']), k=float(L.get('k', 0.0096)), tau=float(L.get('tau', 0.11)),
                                 drag=float(L.get('drag', 0.05)), u_delay=float(L.get('u_delay', 0.06)),
                                 q=tuple(float(v) for v in L.get('q', [400.0, 2500.0, 100.0, 1.0])),
                                 r=float(L.get('r', 1.0 / 60.0 ** 2)), l_p=float(L.get('l_p', 0.35)),
                                 l_v=float(L.get('l_v', 2.5)), u_lim=float(c['out_limit_xy']),
                                 l_b=float(L.get('l_b', 0.0)), noise_p0=float(L.get('noise_p0_m', 0.0)))
            self.lqr = (mk(), mk())
            self.lqr_tune = bool(L.get('autotune', False))
            self.lqr_tune_skip = tuple(L.get('autotune_skip_phases') or ())
            self.lqr_soften_only = bool(L.get('autotune_soften_only', False))
            self.lqr_jit_hi, self.lqr_jit_lo = float(L.get('jitter_hi_rc', 4.0)), float(L.get('jitter_lo_rc', 3.0))
            self.lqr_err_target = float(L.get('err_target_cm', 1.5))
            self.lqr_buf = []
            self.trim_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'autotune', f'trim_{self.n}.json')
            if L.get('trim_memory', False) and os.path.exists(self.trim_path):
                tm = json.load(open(self.trim_path))
                for k, ax in enumerate(self.lqr):
                    ax.b, ax.i = float(tm['b'][k]), float(tm['i'][k])
                self.get_logger().info(f'{self.n}: trim memory {self.trim_path}: b {tm["b"]} m/s^2, i {tm["i"]}')
            self.trim_memory = bool(L.get('trim_memory', False))
            s0 = float(L.get('scale0', 1.0))
            for ax in self.lqr:
                ax.set_scale(s0)
            self.get_logger().info(f'{self.n}: LQR K [i,p,v,a] = {np.round(self.lqr[0].K, 1)} (scale {s0}); '
                                   f'autotune {"ON" if self.lqr_tune else "off"}')
        self.zlqr = None
        if str(c.get('z_ctrl', 'pid')) == 'lqr':
            Z = dict(c.get('z_lqr') or {})
            self.zlqr = AxisLQR(1.0 / float(c['rate_hz']), k=float(Z.get('k', 0.0156)), tau=float(Z.get('tau', 0.08)),
                                drag=float(Z.get('drag', 0.1)), u_delay=float(Z.get('u_delay', 0.05)),
                                q=tuple(float(v) for v in Z.get('q', [400.0, 2500.0, 100.0, 1.0])),
                                r=float(Z.get('r', 1.0 / 60.0 ** 2)), l_p=float(Z.get('l_p', 0.2)),
                                l_v=float(Z.get('l_v', 1.0)), u_lim=float(c.get('direct_span_us', 200.0)),
                                i_lim=float(Z.get('i_lim', 0.5)), l_b=float(Z.get('l_b', 1.0)), b_lim=float(Z.get('b_lim', 2.0)))
            self.zlqr.set_scale(float(Z.get('scale', 0.1)))
            self.z_noise_p0 = float(Z.get('noise_p0_m', 0.0))
            self.get_logger().info(f'{self.n}: height LQR K [i,p,v,a] = {np.round(self.zlqr.K, 1)} (scale {Z.get("scale", 0.1)})')
        self.law_now = None
        self.lqr_tune_log = []
        self.z_lead_s = float(c.get('z_lead_s', 0.0))
        self.R_floor = None
        fp = c.get('floor_plane')
        if fp:
            fp = os.path.expanduser(fp)
            fp = fp if os.path.isabs(fp) else os.path.join(os.path.dirname(os.path.abspath(__file__)), fp)
            self.R_floor = floor_rotation(json.load(open(fp))['n'])
            self.get_logger().info(f'{self.n}: floor-aligned frame from {fp} (tilt '
                                   f'{math.degrees(math.acos(abs(self.R_floor[2, 2]))):.1f} deg)')
        self.z_law = str(c.get('z_law', 'pid'))
        self.z_law_by_phase = dict(c.get('z_law_by_phase') or {})
        Z = dict(c.get('z_tune') or {})
        self.z_tune = bool(Z.get('enabled', False))
        self.z_err_target, self.z_jit_hi = float(Z.get('err_target_cm', 2.0)), float(Z.get('jitter_hi_rc', 15.0))
        self.kz_min, self.kz_max = float(Z.get('kz_min', 0.5)), float(Z.get('kz_max', 3.0))
        self.z_buf, self.z_tune_log, self.zlaw_now = [], [], None
        self.kz = float(c.get('kz', 0.7))
        self.vz_up, self.vz_down = float(c.get('vz_up_max', 0.30)), float(c.get('vz_down_max', 0.20))
        self.alt_law = AltLaw(str(c.get('alt_law', 'fw391')))
        self.vz_log = (float('nan'), float('nan'))
        self.phase = None
        self.create_subscription(String, f'{ns}/trajectory/phase', lambda m: setattr(self, 'phase', m.data), 10)
        self.pub_state = self.create_publisher(ControlState, f'{ns}/drone/control_state', 10)
        self.pub_rc = self.create_publisher(Int16MultiArray, f'{ns}/drone/rc_command', 10)
        self.pub_cmd = self.create_publisher(Int16, f'{ns}/drone/msp_command', 10)
        self.att, self.baro, self.vbat, self.t_link = (np.nan, np.nan), (np.nan, np.nan), np.nan, None
        self.create_subscription(Vector3, f'{ns}/drone/attitude', self.on_att, 10)
        self.create_subscription(Float32MultiArray, f'{ns}/drone/barometer',
                                 lambda m: setattr(self, 'baro', tuple(m.data[:2])), 10)
        self.create_subscription(BatteryState, f'{ns}/drone/battery', lambda m: setattr(self, 'vbat', m.voltage), 10)

        self.state, self.t_state = 'WAIT_FLOOR', self.now_s()
        self.floor = None
        self.I = np.zeros(3)
        self.e_hist = []
        self.t_last = None
        self.stop_requests = 0
        self.done = False
        os.makedirs(os.path.expanduser(cfg['log_dir']), exist_ok=True)
        self.log_path = os.path.join(os.path.expanduser(cfg['log_dir']), time.strftime('%Y%m%d_%H%M%S') + f'_{self.n}_control.csv')
        self.log = open(self.log_path, 'w')
        self.log.write('t,state,sp_x_m,sp_y_m,sp_h_m,tgt_x_dm,tgt_y_dm,tgt_z_dm,pose_x_dm,pose_y_dm,pose_z_dm,pose_age_s,'
                       'tag_yaw_deg,yaw_offset_deg,e_x,e_y,e_z,P_x,I_x,D_x,P_y,I_y,D_y,P_z,I_z,D_z,out_x,out_y,out_z,'
                       'roll,pitch,throttle,aux4,battery_v,att_roll_deg,att_pitch_deg,fw_alt_m,fw_vario_mps,vz_ff_mps,vz_cmd_mps\n')
        self.t0 = self.now_s()
        self.create_timer(self.dt_ctrl, self.step)
        self.get_logger().info(f'{self.n}: gains {cfg["gains"]} Kp {self.Kp} Kd {self.Kd} Ki {self.Ki}; log {self.log_path}')
        self.get_logger().info(f'{self.n}: height law {self.z_law}' + (f' (kz {self.kz}/s, +{self.vz_up}/-{self.vz_down} m/s, '
                               f'{self.alt_law.name} alt-hold law, feed-forward from drone/setpoint_velocity)' if self.z_law == 'rate' else ' (PID on throttle)'))

    def on_pose(self, m):
        p = m.poses[0].position
        if self.R_floor is not None:
            q = self.R_floor @ np.array([p.x, p.y, p.z])
            p = Point(x=float(q[0]), y=float(q[1]), z=float(q[2]))
        now = self.now_s()
        self.pose = (now, p.x, p.y, p.z)
        st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        t_cap = st if 0.0 <= now - st < 0.5 else now
        if self.lqr is not None and (self.state == 'FLYING' or getattr(self, 'land_spot', None) is not None):
            self.lqr[0].measure(now, t_cap, p.x / 10.0)
            self.lqr[1].measure(now, t_cap, p.y / 10.0)
        if self.state == 'WAIT_FLOOR':
            self.zs.append(p.z)
        if self.floor is not None:
            self.zh.append((t_cap, (self.floor - p.z) / 10.0))
            if self.zlqr is not None and self.direct_on:
                w = None
                if self.z_noise_p0 > 0:
                    r2 = (p.x ** 2 + p.y ** 2) / 100.0
                    w = 1.0 / (1.0 + r2 / self.z_noise_p0 ** 2)
                hz = (self.floor - p.z) / 10.0
                self.zlqr.measure(now, t_cap, hz, w,
                                  update_b=hz > float(self.cfg['controller'].get('z_lqr', {}).get('integrate_above_m', 0.05)))

    def on_motors(self, m):
        if len(m.data) < 4:
            return
        v, now = float(np.mean(m.data[:4])), self.now_s()
        tau = float(self.cfg['controller'].get('motor_tau_s', 0.0))
        if self.motor_mean is None or self.motor_t is None or tau <= 0:
            self.motor_mean = v
        else:
            self.motor_mean += (v - self.motor_mean) * min(1.0, max(0.0, now - self.motor_t) / tau)
        self.motor_t = now

    def on_att(self, m):
        self.att, self.t_link = (m.x, m.y), self.now_s()

    def on_setpoint(self, m):
        self.sp = (m.x, m.y, m.z)

    def request_stop(self):
        self.stop_requests += 1
        if self.stop_requests >= 2:
            self.go('DISARMED', 'second Ctrl-C: motors off now')
        elif self.state in ('ARMING', 'FLYING'):
            self.go('LANDING', 'Ctrl-C')
        elif self.state == 'WAIT_FLOOR':
            self.finish()

    def go(self, state, why=''):
        self.get_logger().info(f'{self.n}: {self.state} -> {state}' + (f' ({why})' if why else ''))
        self.state, self.t_state = state, self.now_s()
        if state == 'LANDING':
            c = self.cfg['controller']
            self.land_spot = None
            if self.direct_on:
                self.land_h = (self.floor - self.pose[3]) / 10.0 if (self.pose and self.floor) else 0.0
                self.land_xy = (self.pose[1] / 10.0, self.pose[2] / 10.0) if self.pose else None
                self.land_idle_t = None
                return
            if (c.get('land_xy_hold', False) and self.lqr is not None and self.pose is not None and self.floor
                    and self.now_s() - self.pose[0] <= float(c['pose_stale_s'])
                    and (self.floor - self.pose[3]) / 10.0 > float(c.get('land_handover_h', 0.08))):
                self.land_spot = (self.pose[1] / 10.0, self.pose[2] / 10.0)
                self.get_logger().info(f'{self.n}: landing with x/y hold at ({self.land_spot[0]:.2f}, '
                                       f'{self.land_spot[1]:.2f}) m, descent {float(c.get("land_descent_mps", 0.15)):.2f} m/s')
            else:
                self.pub_cmd.publish(Int16(data=2))

    def finish(self):
        if not self.done:
            if self.lqr is not None and getattr(self, 'trim_memory', False) and self.lqr[0].started and self.now_s() - self.t0 > 30:
                json.dump({'b': [ax.b for ax in self.lqr], 'i': [ax.i for ax in self.lqr], 'saved': time.strftime('%Y-%m-%d %H:%M:%S')},
                          open(self.trim_path, 'w'), indent=1)
                self.get_logger().info(f'{self.n}: trim memory saved: b {[round(ax.b, 3) for ax in self.lqr]} m/s^2')
            self.done = True
            self.log.close()
            self.get_logger().info(f'{self.n}: done. Log {self.log_path}')

    def step(self):
        if self.done:
            return
        c = self.cfg['controller']
        now = self.now_s()
        age = now - self.pose[0] if self.pose else 99.0
        roll = pitch = yaw_stick = 1500
        throttle, aux4 = 1000, 1000
        e = P = I = D = out = np.full(3, np.nan)
        tgt = np.full(3, np.nan)
        yaw_off = 0.0

        if self.state == 'WAIT_FLOOR':
            if self.t_link is None or now - self.t_link > 1.0:
                self.get_logger().info(f'{self.n}: waiting for link.py telemetry (/{self.n}/drone/attitude)',
                                       throttle_duration_sec=3.0)
            elif c.get('arm_service', False) and not self.arm_requested:
                pass
            elif len(self.zs) >= int(c['floor_samples']):
                self.floor = statistics.median(self.zs[-int(c['floor_samples']):])
                if self.yaw_ref is None and self.yaw is not None:
                    self.yaw_ref = self.yaw[1]
                    self.get_logger().info(f'{self.n}: heading reference = take-off heading {self.yaw_ref:.1f} deg')
                self.go('ARMING', f'floor at {self.floor:.1f} dm from the camera')
        elif self.state == 'ARMING':
            aux4 = 1500
            if now - self.t_state >= float(c['arm_time_s']):
                self.go('FLYING')
                self.t_last = now
        elif self.state == 'FLYING':
            aux4 = 1500
            if self.phase == 'land':
                self.go('LANDING', 'trajectory finished')
            elif c.get('land_setpoint_z') is not None and self.sp is not None and self.sp[2] <= float(c['land_setpoint_z']):
                self.go('LANDING', f'setpoint z {self.sp[2]:.2f} m (swarm_controller land)')
            elif age > float(c['pose_lost_land_s']):
                self.go('LANDING', f'no pose for {age:.1f} s')
            else:
                if self.sp is None:
                    tgt = np.array([self.pose[1], self.pose[2], self.floor]) if not hasattr(self, 'spot') else self.spot
                    self.spot = tgt
                else:
                    tgt = np.array([self.sp[0] * 10.0, self.sp[1] * 10.0, self.floor - self.sp[2] * 10.0])
                if age > float(c['pose_stale_s']):
                    throttle = self.zI if self.direct_on else 1500
                else:
                    pose = np.array(self.pose[1:4])
                    dt = now - self.t_last
                    e = tgt - pose
                    self.I += self.Ki / 6.0 * e * dt
                    self.e_hist.append(e)
                    self.e_hist = self.e_hist[-7:]
                    e_old = self.e_hist[0] if len(self.e_hist) == 7 else e
                    P, I = self.Kp * e, self.I.copy()
                    D = self.Kd * (e - e_old) / max(dt, 1e-3)
                    ff = np.zeros(3)
                    if self.ff_acc_xy and self.sp_a is not None and now - self.sp_a[0] < 0.3:
                        ff[:2] = self.ff_acc_xy * np.array(self.sp_a[1:3])
                    out = np.clip(P + I + D + ff, -self.lim, self.lim)
                    law = self.xy_law_by_phase.get(self.phase, self.xy_law)
                    if law != self.law_now:
                        self.get_logger().info(f'{self.n}: x/y law {law} (phase {self.phase})')
                        if law == 'lqr':
                            for k in (0, 1):
                                self.lqr[k].seed_integral(self.I[k])
                        self.law_now = law
                    if law == 'lqr':
                        sv = self.sp_v[1:3] if (self.sp_v is not None and now - self.sp_v[0] < 0.3) else (0.0, 0.0)
                        sa = self.sp_a[1:3] if (self.sp_a is not None and now - self.sp_a[0] < 0.3) else (0.0, 0.0)
                        airborne = (self.floor - pose[2]) / 10.0 > float(c.get('integrate_above_m', 0.15))
                        for k in (0, 1):
                            out[k] = self.lqr[k].step(now, tgt[k] / 10.0, sv[k], sa[k], integrate=airborne)
                        if self.lqr_tune and self.phase not in (None, 'climb', 'descend', 'land', *self.lqr_tune_skip):
                            self.lqr_buf.append((out[0], out[1], math.hypot(e[0], e[1]) * 10.0))
                            if len(self.lqr_buf) >= int(5.0 * float(c['rate_hz'])):
                                self.lqr_adapt()
                            P[k], I[k], D[k] = np.nan, self.lqr[k].i, self.lqr[k].x[1]
                    if self.yaw is not None and self.yaw_ref is not None and now - self.yaw[0] < 1.0:
                        yaw_off = (self.yaw[1] - self.yaw_ref + 180.0) % 360.0 - 180.0
                        kyaw = float(c.get('yaw_hold_kp', 0.0))
                        if kyaw:
                            lim = float(c.get('yaw_hold_lim', 40.0))
                            yaw_stick = 1500 + float(np.clip(-kyaw * yaw_off, -lim, lim))
                    d = math.radians(yaw_off)
                    fwd = float(np.clip(out[0] * math.cos(d) + out[1] * math.sin(d), -self.lim[0], self.lim[0]))
                    rgt = float(np.clip(-out[0] * math.sin(d) + out[1] * math.cos(d), -self.lim[1], self.lim[1]))
                    pitch, roll, throttle = 1500 + fwd, 1500 + rgt, 1500 - out[2]
                    zlaw = self.z_law_by_phase.get(self.phase, self.z_law)
                    climb_ok = bool(c.get('direct_in_climb', False)) and self.phase == 'climb'
                    if zlaw == 'direct' and not self.direct_on and ((self.phase in (None, 'climb') and not climb_ok)
                            or (self.floor - self.pose[3]) / 10.0 < float(c.get('direct_min_h', 0.3))):
                        zlaw = 'rate'
                    if zlaw != self.zlaw_now:
                        self.get_logger().info(f'{self.n}: height law {zlaw} (phase {self.phase})')
                        self.zlaw_now = zlaw
                    if zlaw == 'direct':
                        h, h_tgt = (self.floor - pose[2]) / 10.0, (self.floor - tgt[2]) / 10.0
                        vff = self.sp_v[3] if (self.sp_v is not None and now - self.sp_v[0] < 0.3) else 0.0
                        aff = self.sp_a[3] if (self.sp_a is not None and now - self.sp_a[0] < 0.3) else 0.0
                        throttle, ez, vz_est = self.direct_throttle(now, h, h_tgt, vff, aff, dt)
                        P[2], I[2], D[2], out[2] = ez, self.zI, vff, vz_est
                        self.vz_log = (vff, vz_est)
                    elif self.direct_on:
                        h, h_tgt = (self.floor - pose[2]) / 10.0, (self.floor - tgt[2]) / 10.0
                        throttle, _, _ = self.direct_throttle(now, h, h_tgt, 0.0, 0.0, dt)
                    if zlaw == 'rate' and not self.direct_on:
                        h, h_tgt = (self.floor - pose[2]) / 10.0, (self.floor - tgt[2]) / 10.0
                        vff = self.sp_v[3] if (self.sp_v is not None and now - self.sp_v[0] < 0.3) else 0.0
                        if self.z_lead_s and self.sp_a is not None and now - self.sp_a[0] < 0.3:
                            vff += self.z_lead_s * self.sp_a[3]
                        ez = h_tgt - h
                        dz = float(c.get('z_err_deadband_m', 0.0))
                        ez = 0.0 if abs(ez) < dz else ez - math.copysign(dz, ez)
                        vz = max(-self.vz_down, min(self.vz_up, vff + self.kz * ez))
                        tf = float(c.get('vz_filter_s', 0.0))
                        if tf > 0:
                            self.vz_f = getattr(self, 'vz_f', vz)
                            self.vz_f += (vz - self.vz_f) * min(1.0, self.dt_ctrl / tf)
                            vz = self.vz_f
                        if vz < 0:
                            vz = max(-self.vz_down, vz / float(c.get('down_gain', 1.0)))
                        throttle = 1500 + self.alt_law.throttle_for_rate(vz)
                        self.I[2] = 0.0
                        P[2], I[2], D[2], out[2] = self.kz * (h_tgt - h), 0.0, vff, vz
                        self.vz_log = (vff, vz)
                        if self.z_tune and self.phase not in (None, 'climb', 'descend', 'land'):
                            self.z_buf.append((throttle, (h_tgt - h) * 100.0))
                            if len(self.z_buf) >= int(5.0 * float(c['rate_hz'])):
                                self.z_adapt()
                self.t_last = now
        elif self.state == 'LANDING' and self.direct_on:
            aux4 = 1500
            dt = now - self.t_last if self.t_last else self.dt_ctrl
            self.t_last = now
            h = (self.floor - self.pose[3]) / 10.0 if self.pose else 0.0
            self.land_h = max(0.0, self.land_h - float(c.get('land_descent_mps', 0.15)) * dt)
            if self.land_idle_t is None and (h <= float(c.get('land_handover_h', 0.08)) or age > float(c['pose_lost_land_s'])):
                self.land_idle_t = now
                self.get_logger().info(f'{self.n}: landing: throttle to idle ({h:.2f} m)')
            if self.land_idle_t is None:
                throttle, _, _ = self.direct_throttle(now, h, self.land_h, -float(c.get('land_descent_mps', 0.15)), 0.0, dt)
            else:
                start = getattr(self, 'z_last_thr', None) if self.zlqr is not None else None
                throttle = max(1100.0, (start or self.zI) - 400.0 * (now - self.land_idle_t))
                if now - self.land_idle_t >= float(c.get('land_time_s', 6.0)):
                    self.go('DISARMED', 'landing time over')
            if self.land_xy is not None and age <= float(c['pose_stale_s']) and self.lqr is not None:
                out_xy = [self.lqr[k].step(now, self.land_xy[k], 0.0, 0.0, integrate=False) for k in (0, 1)]
                if self.yaw is not None and self.yaw_ref is not None and now - self.yaw[0] < 1.0:
                    yaw_off = (self.yaw[1] - self.yaw_ref + 180.0) % 360.0 - 180.0
                d = math.radians(yaw_off)
                pitch = 1500 + float(np.clip(out_xy[0] * math.cos(d) + out_xy[1] * math.sin(d), -self.lim[0], self.lim[0]))
                roll = 1500 + float(np.clip(-out_xy[0] * math.sin(d) + out_xy[1] * math.cos(d), -self.lim[1], self.lim[1]))
        elif self.state == 'LANDING':
            aux4, throttle = 1500, int(c['land_throttle'])
            if getattr(self, 'land_spot', None) is not None:
                h = (self.floor - self.pose[3]) / 10.0
                if age > float(c['pose_lost_land_s']) or h <= float(c.get('land_handover_h', 0.08)) or \
                        now - self.t_state > float(c.get('land_descent_timeout_s', 15.0)):
                    why = ('no pose' if age > float(c['pose_lost_land_s']) else
                           f'{h:.2f} m above the floor' if h <= float(c.get('land_handover_h', 0.08)) else 'descent timeout')
                    self.get_logger().info(f'{self.n}: landing: firmware land from here ({why})')
                    self.land_spot = None
                    self.t_state = now
                    self.pub_cmd.publish(Int16(data=2))
                else:
                    vz = -float(c.get('land_descent_mps', 0.15)) / float(c.get('down_gain', 1.0))
                    throttle = 1500 + self.alt_law.throttle_for_rate(max(-self.vz_down / float(c.get('down_gain', 1.0)), vz))
                    if age <= float(c['pose_stale_s']):
                        out_xy = [self.lqr[k].step(now, self.land_spot[k], 0.0, 0.0, integrate=False) for k in (0, 1)]
                        if self.yaw is not None and self.yaw_ref is not None and now - self.yaw[0] < 1.0:
                            yaw_off = (self.yaw[1] - self.yaw_ref + 180.0) % 360.0 - 180.0
                        d = math.radians(yaw_off)
                        fwd = float(np.clip(out_xy[0] * math.cos(d) + out_xy[1] * math.sin(d), -self.lim[0], self.lim[0]))
                        rgt = float(np.clip(-out_xy[0] * math.sin(d) + out_xy[1] * math.cos(d), -self.lim[1], self.lim[1]))
                        pitch, roll = 1500 + fwd, 1500 + rgt
                        tgt = np.array([self.land_spot[0] * 10.0, self.land_spot[1] * 10.0, self.pose[3]])
            elif now - self.t_state >= float(c['land_time_s']):
                self.go('DISARMED', 'landing time over')
        elif self.state == 'DISARMED':
            if now - self.t_state >= 0.5:
                self.finish()
                return

        rc = [int(round(v)) for v in (roll, pitch, throttle, yaw_stick, 1500, 1500, self.aux3, aux4)]
        self.pub_rc.publish(Int16MultiArray(data=rc))
        self.write_log(now, age, tgt, e, P, I, D, out, yaw_off, roll, pitch, throttle, aux4)
        self.publish_state(age, tgt)

    def climb_rate(self, now):
        w = float(self.cfg['controller'].get('direct_vel_window_s', 0.15))
        pts = [(t, h) for t, h in self.zh if now - t <= w + 0.05]
        if len(pts) < 3:
            return 0.0
        t = np.array([a for a, _ in pts]); h = np.array([b for _, b in pts]); t = t - t.mean()
        return float(np.sum(t * (h - h.mean())) / max(np.sum(t * t), 1e-6))

    def direct_throttle(self, now, h, h_tgt, v_ref, a_ref, dt):
        c = self.cfg['controller']
        G = float(c.get('direct_g_per_us', 0.0156))
        kp, kd, ki = float(c.get('direct_kp', 400.0)), float(c.get('direct_kd', 290.0)), float(c.get('direct_ki', 150.0))
        if not self.direct_on:
            seed = str(c.get('direct_hover_seed', 'motors'))
            self.zI = (self.motor_mean if seed == 'motors' and self.motor_mean and self.motor_mean > 1300
                       else float(c.get('direct_hover', 1630.0)))
            self.direct_on, self.aux3 = True, 1000
            self.get_logger().info(f'{self.n}: height law direct (alt-hold off), hover {self.zI:.0f}'
                                   + (' - height LQR' if self.zlqr is not None else ''))
            if self.zlqr is not None:
                self.zlqr.reset(h)
                self.zlqr.x[1] = self.climb_rate(now)
                self.zlqr.started = True
        v = self.climb_rate(now)
        e = h_tgt - h
        if self.zlqr is not None:
            Zc = c.get('z_lqr', {})
            airborne_z = h > float(Zc.get('integrate_above_m', 0.05))
            if h < float(Zc.get('liftoff_h_m', 0.0)) and h_tgt > h + float(Zc.get('liftoff_lead_m', 0.03)):
                h_tgt, v_ref, a_ref = h + float(Zc.get('liftoff_lead_m', 0.03)), 0.0, 0.0
            u = self.zlqr.step(now, h_tgt, v_ref, a_ref, integrate=airborne_z)
            thr = float(np.clip(self.zI + u, 1150.0, 1950.0))
            self.z_last_thr = thr
            return thr, e, float(self.zlqr.x[1])
        band = float(c.get('direct_i_band_m', 0.10))
        if abs(e) < band:
            self.zI = float(np.clip(self.zI + ki * e * dt, 1350.0, 1900.0))
        elif c.get('direct_i_outside', False):
            self.zI = float(np.clip(self.zI + ki * math.copysign(band, e) * dt, 1350.0, 1900.0))
        ec = float(np.clip(e, -float(c.get('direct_e_clip_m', 0.20)), float(c.get('direct_e_clip_m', 0.20))))
        span = float(c.get('direct_span_us', 200.0))
        thr = self.zI + kp * ec + kd * (v_ref - v) + a_ref / G
        thr = float(np.clip(thr, self.zI - span, self.zI + span))
        return float(np.clip(thr, 1150.0, 1950.0)), e, v

    def z_adapt(self):
        b = np.array(self.z_buf)
        self.z_buf = []
        n = 11
        jit = float(np.std((b[:, 0] - np.convolve(b[:, 0], np.ones(n) / n, 'same'))[n:-n]))
        err = float(np.sqrt(np.mean(b[:, 1] ** 2)))
        k0 = self.kz
        k = k0 * 0.8 if jit > self.z_jit_hi else (k0 * 1.15 if err > self.z_err_target else k0)
        self.kz = max(self.kz_min, min(self.kz_max, k))
        self.get_logger().info(f'{self.n}: z tune: height error {err:.1f} cm, throttle jitter {jit:.1f} RC -> kz {k0:.2f} -> {self.kz:.2f}')
        self.z_tune_log.append(dict(t=self.now_s() - self.t0, err_cm=err, jitter_rc=jit, kz=self.kz))
        path = os.path.join(os.path.expanduser(self.cfg['log_dir']), os.path.basename(self.log_path).replace('_control.csv', '_z_tune.json'))
        json.dump(self.z_tune_log, open(path, 'w'), indent=1)

    def lqr_adapt(self):
        b = np.array(self.lqr_buf)
        self.lqr_buf = []
        n = 11
        hp = b[:, :2] - np.array([np.convolve(b[:, k], np.ones(n) / n, 'same') for k in (0, 1)]).T
        jit = float(np.sqrt(np.mean(hp[n:-n] ** 2)))
        err = float(np.sqrt(np.mean(b[:, 2] ** 2)))
        s0 = self.lqr[0].scale
        stiffen = (jit < self.lqr_jit_lo and err > self.lqr_err_target) and not self.lqr_soften_only
        s = s0 * 0.7 if jit > self.lqr_jit_hi else (s0 * 1.15 if stiffen else s0)
        s = max(0.05, min(1.5, s))
        if s != s0:
            for ax in self.lqr:
                ax.set_scale(s)
        self.get_logger().info(f'{self.n}: LQR tune: jitter {jit:.1f} RC, path error {err:.1f} cm -> stiffness {s0:.3f} -> {s:.3f} '
                               f'(K p {self.lqr[0].K[1]:.0f}, v {self.lqr[0].K[2]:.0f} RC)')
        self.lqr_tune_log.append(dict(t=self.now_s() - self.t0, jitter_rc=jit, err_cm=err, scale=s, K=self.lqr[0].K.tolist()))
        path = os.path.join(os.path.expanduser(self.cfg['log_dir']), os.path.basename(self.log_path).replace('_control.csv', '_lqr_tune.json'))
        json.dump(self.lqr_tune_log, open(path, 'w'), indent=1)

    def write_log(self, now, age, tgt, e, P, I, D, out, yaw_off, roll, pitch, throttle, aux4):
        sp = self.sp or (np.nan, np.nan, np.nan)
        pose = self.pose[1:4] if self.pose else (np.nan,) * 3
        vals = [now - self.t0, self.state, *sp, *tgt, *pose, age, self.yaw[1] if self.yaw else np.nan, yaw_off,
                *e, P[0], I[0], D[0], P[1], I[1], D[1], P[2], I[2], D[2], *out, roll, pitch, throttle, aux4,
                self.vbat, self.att[0], self.att[1], self.baro[0], self.baro[1], *self.vz_log]
        self.log.write(','.join(v if isinstance(v, str) else f'{float(v):.4f}' for v in vals) + '\n')

    def publish_state(self, age, tgt):
        if self.t_link is None and self.state == 'WAIT_FLOOR':
            return
        m = ControlState()
        m.header.stamp = self.get_clock().now().to_msg()
        nan = float('nan')
        if self.pose:
            m.est_x_m, m.est_y_m = self.pose[1] / 10.0, self.pose[2] / 10.0
            m.est_h_m = (self.floor - self.pose[3]) / 10.0 if self.floor else nan
            m.raw_cam_x_m, m.raw_cam_y_m, m.raw_cam_z_m = self.pose[1] / 10.0, self.pose[2] / 10.0, self.pose[3] / 10.0
            if bool(self.cfg['controller'].get('publish_filtered_est', True)):
                if self.lqr is not None and self.lqr[0].started and self.lqr[1].started:
                    m.est_x_m, m.est_y_m = float(self.lqr[0].x[0]), float(self.lqr[1].x[0])
                if self.zlqr is not None and self.direct_on and self.zlqr.started and self.floor:
                    m.est_h_m = float(self.zlqr.x[0])
        else:
            m.est_x_m = m.est_y_m = m.est_h_m = m.raw_cam_x_m = m.raw_cam_y_m = m.raw_cam_z_m = nan
        if np.all(np.isfinite(tgt)) and self.floor:
            m.tgt_x_m, m.tgt_y_m, m.tgt_h_m = tgt[0] / 10.0, tgt[1] / 10.0, (self.floor - tgt[2]) / 10.0
            m.err_x_cm = (m.tgt_x_m - m.est_x_m) * 100.0
            m.err_y_cm = (m.tgt_y_m - m.est_y_m) * 100.0
            m.err_h_cm = (m.tgt_h_m - m.est_h_m) * 100.0
        else:
            m.tgt_x_m = m.tgt_y_m = m.tgt_h_m = m.err_x_cm = m.err_y_cm = m.err_h_cm = nan
        m.vel_x_mps, m.vel_y_mps, m.vel_h_mps = self.vel[0] / 10.0, self.vel[1] / 10.0, -self.vel[2] / 10.0
        m.pose_age_s = float(min(age, 99.0))
        m.state = {'WAIT_FLOOR': DISARMED, 'ARMING': ARMED, 'FLYING': FLYING, 'LANDING': LANDING}.get(self.state, DISARMED)
        if self.state == 'WAIT_FLOOR' and self.arm_requested:
            m.state = ARMED
        m.ground_cam_z_m = self.floor / 10.0 if self.floor else nan
        self.pub_state.publish(m)


def main():
    cfg = yaml.safe_load(open(sys.argv[1] if len(sys.argv) > 1 else
                              os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config.yaml')))
    rclpy.init()
    node = Controller(cfg)
    signal.signal(signal.SIGINT, lambda *_: node.request_stop())
    signal.signal(signal.SIGTERM, lambda *_: node.request_stop())
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.finish()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
