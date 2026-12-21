import collections
import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import scipy.linalg

G0 = 9.80665
DT = 0.01
HIST = 40
DEG = math.pi / 180.0
PI = math.pi


class Params(dict):
    __getattr__ = dict.__getitem__
    def __setattr__(self, k, v):
        if k not in self:
            raise KeyError(k)
        self[k] = v


def default_params(**over):
    p = Params(
        xy_k=0.0096, xy_tau=0.11, xy_drag=0.05,
        xy_lqr_q=(400.0, 2500.0, 100.0, 1.0), xy_lqr_r=1.0 / 60.0 ** 2,
        xy_u_delay=0.06, xy_lqr_lp=0.35, xy_lqr_lv=2.5,
        xy_lqr_lb=0.0, xy_lqr_b_lim=1.0, xy_lqr_scale=1.0,
        xy_K_i=4.898085, xy_K_p=17.21297, xy_K_v=14.74841, xy_K_a=1.082194,
        xy_u_lim=120.0, xy_i_lim=0.3, xy_a_src=0.0, xy_a_lpf_hz=8.0, xy_int_above=0.15,
        z_kfac=10.98345, z_tau=0.05, z_drag=0.3,
        z_K_i=13.38519, z_K_p=38.39496, z_K_v=12.55538, z_K_a=0.6373921,
        z_thr_min=1150.0, z_thr_max=1900.0, z_i_lim=1.0, z_lb=2.0, z_b_lim=4.0, z_int_above=0.15,
        kf_xy_sig_a=0.35, kf_xy_sig_b=0.08, kf_cam_sig_xy=0.006, kf_gate=0.25, kf_gate_n=8.0,
        kf_z_sig_a=0.6, kf_z_sig_ba=0.05, kf_z_sig_bb=0.03, kf_cam_sig_z=0.008, kf_baro_sig=0.25,
        kf_use_baro=0.0, kf_max_age=0.38, yaw_k=0.0,
        to_thr_start=1550.0, to_ramp=30.0, to_liftoff_h=0.05, to_hover_max=1850.0, to_climb_v=0.15,
        to_climb_a=0.5, to_h=0.5, hover_nom=1650.0, land_v=0.12, land_touch_h=0.04, blind_land_s=2.0,
        blind_mode=0.0, h_max=2.0, fence_xy=1.6, tilt_kill_deg=45.0, stream_timeout=0.3,
        to_xy_lim=120.0, trim_pitch=0.0, trim_roll=0.0, to_climb_fast_v=0.3, to_fast_until=0.35,
        to_slew=600.0, to_hold_s=1.5, to_ceiling_over=0.4, to_max_s=30.0,
        m_type=0.0, m_cx=0.0, m_cy=0.0, m_h=1.0, m_r=0.5, m_slot=0.0, m_dir=1.0, m_speed=0.08, m_ramp_v=4.0,
        m_dur=0.0, m_az=0.12, m_f=0.14, m_wphase=0.0, m_ramp_w=4.0, m_alat=0.0, m_psi=0.0, m_t_move=6.0,
        yh_on=1.0, yh_sign=1.0, yh_kp=2.5, yh_ki=1.0, yh_i_max=120.0, yh_max=200.0, yh_db=1.0,
        yh_fresh_s=0.3, yh_thr_band=150.0, yh_h_drop=0.05, yh_k=0.152, yh_bw=0.0, yh_slip=1.0,
        u_lpf_hz=0.0, thr_lpf_hz=0.0, yh_lpf_hz=0.0, u_slew=0.0,
        xy_law_fw=0.0,
    )
    p.update(over)
    return p


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap_pi(a):
    return (a + PI) % (2 * PI) - PI


def lpf_a(hz):
    if hz <= 0:
        return 1.0
    w = 2 * PI * hz * DT
    return w / (1 + w)


def kf_predict(x, P, F, g, u, Q):
    x[:] = F @ x + g * u
    P[:] = F @ P @ F.T + Q


def kf_update(x, P, h, z, r, x2=None, z2=0.0):
    Ph = P @ h
    S = r + h @ Ph
    if S <= 1e-12:
        return 0.0
    K = Ph / S
    inn = z - h @ x
    x += K * inn
    if x2 is not None:
        x2 += K * (z2 - h @ x2)
    P[:] = P - np.outer(K, Ph)
    P[:] = 0.5 * (P + P.T)
    return inn


@dataclass
class Hist:
    t: float = 0.0
    sx: np.ndarray = field(default_factory=lambda: np.zeros(3))
    sy: np.ndarray = field(default_factory=lambda: np.zeros(3))
    sz: np.ndarray = field(default_factory=lambda: np.zeros(4))
    Pxy: np.ndarray = field(default_factory=lambda: np.eye(3))
    Pz: np.ndarray = field(default_factory=lambda: np.eye(4))
    af: float = 0.0
    ar: float = 0.0
    az: float = 0.0
    yaw: float = 0.0
    baro: Optional[float] = None
    mf: int = 0


@dataclass
class Pose:
    t_cap: float
    x: float
    y: float
    h: float
    yaw: Optional[float] = None


class Estimator:
    def __init__(self, prm):
        self.p = prm
        self.hist = []
        self.build()
        self.have_pose = False
        self.gate_xy = self.gate_z = 0
        self.last_fused_cap = -1e9
        self.t_last_pose = -1e9
        self.poses = self.refused = self.stale = 0
        self.gated_last = False
        self.bb_init = False
        self.yaw_off = 0.0

    def build(self):
        p, dt = self.p, DT
        d = p.xy_drag
        self.Fxy = np.array([[1, dt - 0.5 * d * dt * dt, 0.5 * dt * dt], [0, 1 - d * dt, dt], [0, 0, 1]])
        self.gxy = np.array([0.5 * dt * dt, dt, 0.0])
        self.Qxy = np.outer(self.gxy, self.gxy) * p.kf_xy_sig_a ** 2
        self.Qxy[2, 2] += p.kf_xy_sig_b ** 2 * dt
        self.Fz = np.array([[1, dt, -0.5 * dt * dt, 0], [0, 1, -dt, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        self.gz = np.array([0.5 * dt * dt, dt, 0, 0])
        self.Qz = np.outer(self.gz, self.gz) * p.kf_z_sig_a ** 2
        self.Qz[2, 2] += p.kf_z_sig_ba ** 2 * dt
        self.Qz[3, 3] += p.kf_z_sig_bb ** 2 * dt

    def at(self, k):
        return self.hist[-1 - k]

    def hdg(self, e):
        return e.yaw + self.yaw_off

    @staticmethod
    def world_acc(af, ar, d):
        c, s = math.cos(d), math.sin(d)
        return af * c - ar * s, af * s + ar * c

    def reset(self, x, y, h, t, yaw):
        e = Hist(t=t)
        e.sx[0], e.sy[0], e.sz[0] = x, y, h
        e.Pxy = np.diag([0.01, 0.04, 0.25])
        e.Pz = np.diag([0.01, 0.04, 0.25, 1.0])
        e.yaw = yaw
        self.hist = [e]
        self.bb_init = False

    def step(self, prev, e):
        p = self.p
        e.sx, e.sy, e.sz = prev.sx.copy(), prev.sy.copy(), prev.sz.copy()
        Pxy, Pz = prev.Pxy.copy(), prev.Pz.copy()
        ax, ay = self.world_acc(e.af, e.ar, self.hdg(prev))
        Ptmp = Pxy.copy()
        kf_predict(e.sx, Pxy, self.Fxy, self.gxy, ax, self.Qxy)
        kf_predict(e.sy, Ptmp, self.Fxy, self.gxy, ay, self.Qxy)
        kf_predict(e.sz, Pz, self.Fz, self.gz, e.az, self.Qz)
        if e.mf & 8:
            e.sz[0], e.sz[1] = prev.sz[0], 0.0
        if e.mf & 4:
            e.sx[0], e.sy[0], e.sz[0] = prev.sx[0], prev.sy[0], prev.sz[0]
            e.sx[1] = e.sy[1] = e.sz[1] = 0.0
        if e.mf & (4 | 8 | 16):
            e.sx[2], e.sy[2] = prev.sx[2], prev.sy[2]
        if e.baro is not None and p.kf_use_baro > 0.5:
            h = np.array([1.0, 0, 0, 1.0])
            inn = e.baro - (e.sz[0] + e.sz[3])
            if not self.bb_init or abs(inn) > 0.6:
                e.sz[3] = e.baro - e.sz[0]
                self.bb_init = True
            else:
                kf_update(e.sz, Pz, h, e.baro, p.kf_baro_sig ** 2)
        e.Pxy, e.Pz = Pxy, Pz

    def meas_update(self, e, m):
        p = self.p
        frac = max(0.0, m.t_cap - e.t)
        if m.yaw is not None and p.yaw_k > 0:
            mm = wrap_pi(m.yaw - e.yaw)
            self.yaw_off = wrap_pi(self.yaw_off + p.yaw_k * wrap_pi(mm - self.yaw_off))
        Pxy, Pz = e.Pxy, e.Pz
        rx = m.x - (e.sx[0] + e.sx[1] * frac)
        ry = m.y - (e.sy[0] + e.sy[1] * frac)
        rz = m.h - (e.sz[0] + e.sz[1] * frac)
        ok_xy = 1 if math.hypot(rx, ry) < p.kf_gate else 0
        ok_z = 1 if abs(rz) < p.kf_gate else 0
        self.gated_last = not (ok_xy and ok_z)
        if not ok_xy:
            self.gate_xy += 1
            if self.gate_xy >= int(p.kf_gate_n):
                ok_xy = 2
        else:
            self.gate_xy = 0
        if not ok_z:
            self.gate_z += 1
            if self.gate_z >= int(p.kf_gate_n):
                ok_z = 2
        else:
            self.gate_z = 0
        if ok_xy == 2:
            e.sx[:] = [m.x, 0, 0]
            e.sy[:] = [m.y, 0, 0]
            e.Pxy = Pxy = np.diag([0.01, 0.04, 0.25])
            self.gate_xy = 0
        elif ok_xy:
            h3 = np.array([1.0, 0, 0])
            bx, by = e.sx[2], e.sy[2]
            kf_update(e.sx, Pxy, h3, m.x - e.sx[1] * frac, p.kf_cam_sig_xy ** 2, e.sy, m.y - e.sy[1] * frac)
            if e.mf & (4 | 8 | 16):
                e.sx[2], e.sy[2] = bx, by
            if e.mf & 4:
                e.sx[1] = e.sy[1] = 0.0
        if ok_z == 2:
            e.sz[0], e.sz[1] = m.h, 0.0
            Pz[0, 0] += 0.01
            Pz[1, 1] += 0.04
            self.gate_z = 0
        elif ok_z:
            kf_update(e.sz, Pz, np.array([1.0, 0, 0, 0]), m.h - e.sz[1] * frac, p.kf_cam_sig_z ** 2)
        if not ok_xy and not ok_z:
            self.refused += 1
        else:
            self.t_last_pose = m.t_cap
        self.poses += 1

    def fuse(self, poses, t_tick, ground):
        if not poses:
            return
        if self.have_pose and ground and (t_tick - self.t_last_pose) > 0.5:
            self.have_pose = False
        start = 0
        if not self.hist or not self.have_pose:
            m = poses[0]
            self.reset(m.x, m.y, m.h, t_tick, self._yaw_last)
            self.have_pose = True
            self.last_fused_cap = m.t_cap
            self.t_last_pose = m.t_cap
            self.poses += 1
            start = 1
        for m in poses[start:]:
            if m.t_cap <= self.last_fused_cap:
                self.stale += 1
                continue
            age = self.at(0).t - m.t_cap
            if age > p_max_age(self.p) or age < -0.05:
                self.stale += 1
                continue
            k = 0
            while k < len(self.hist) - 1 and self.at(k).t > m.t_cap:
                k += 1
            self.last_fused_cap = m.t_cap
            self.meas_update(self.at(k), m)
            for j in range(k - 1, -1, -1):
                self.step(self.at(j + 1), self.at(j))

    _yaw_last = 0.0


def p_max_age(p):
    return p.kf_max_age


def smooth_in(t, T, d):
    if T <= 0 or t >= T:
        return 1.0 if d == 0 else 0.0
    if t <= 0:
        return 0.0
    k = PI / T
    if d == 0:
        return 0.5 - 0.5 * math.cos(k * t)
    if d == 1:
        return 0.5 * k * math.sin(k * t)
    return 0.5 * k * k * math.cos(k * t)


def quintic(p0, v0, a0, p1, v1, a1, T):
    T2, T3, T4, T5 = T * T, T ** 3, T ** 4, T ** 5
    r0 = p1 - (p0 + v0 * T + 0.5 * a0 * T2)
    r1 = v1 - (v0 + a0 * T)
    r2 = a1 - a0
    return [p0, v0, 0.5 * a0,
            (10 * r0 - 4 * r1 * T + 0.5 * r2 * T2) / T3,
            (-15 * r0 + 7 * r1 * T - r2 * T2) / T4,
            (6 * r0 - 3 * r1 * T + 0.5 * r2 * T2) / T5]


def qeval(c, t):
    p = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))))
    v = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])))
    a = 2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5]))
    return p, v, a


class Mission:
    def __init__(self, p):
        self.p = p

    def lap_time(self):
        p = self.p
        if p.m_r < 0.01 or p.m_speed <= 0 or p.m_dur <= 0:
            return 0.0
        return p.m_dur * 2 * PI * p.m_r / p.m_speed

    def t_end(self):
        if int(self.p.m_type) == 1:
            Tc = self.lap_time()
            return Tc + min(self.p.m_ramp_v, Tc)
        return self.p.m_dur

    def eval(self, tau):
        P = self.p
        Tend = self.t_end()
        tau = clampf(tau, 0.0, Tend)
        W, A = 2 * PI * P.m_f, P.m_az
        Trw = min(P.m_ramp_w, 0.5 * Tend)
        e0, e1, e2 = (smooth_in(Tend - tau, Trw, d) for d in (0, 1, 2))
        a0, a1, a2 = (smooth_in(tau, Trw, d) for d in (0, 1, 2))
        g0 = a0 * e0
        g1 = a1 * e0 - a0 * e1
        g2 = a2 * e0 - 2 * a1 * e1 + a0 * e2
        if Tend <= 0:
            g0 = g1 = g2 = 0.0
        ph = W * tau + P.m_wphase
        sn, cs = math.sin(ph), math.cos(ph)
        w0 = g0 * sn
        w1 = g1 * sn + g0 * W * cs
        w2 = g2 * sn + 2 * g1 * W * cs - g0 * W * W * sn
        p, v, a = [0.0] * 3, [0.0] * 3, [0.0] * 3
        p[2], v[2], a[2] = P.m_h + A * w0, A * w1, A * w2
        if int(P.m_type) == 1:
            r = P.m_r
            w = P.m_speed / max(r, 0.01)
            Tr = min(P.m_ramp_v, self.lap_time())
            if Tr <= 0:
                s, sd, Sint = 1.0, 0.0, tau
            elif tau < Tr:
                k = PI / Tr
                s = 0.5 - 0.5 * math.cos(k * tau)
                sd = 0.5 * k * math.sin(k * tau)
                Sint = 0.5 * tau - 0.5 * math.sin(k * tau) / k
            elif tau > Tend - Tr:
                u, k = Tend - tau, PI / Tr
                s = 0.5 - 0.5 * math.cos(k * u)
                sd = -0.5 * k * math.sin(k * u)
                Sint = (Tend - Tr) - (0.5 * u - 0.5 * math.sin(k * u) / k)
            else:
                s, sd, Sint = 1.0, 0.0, 0.5 * Tr + (tau - Tr)
            d = 1.0 if P.m_dir >= 0 else -1.0
            th, thd, thdd = P.m_slot + d * w * Sint, d * w * s, d * w * sd
            c, sn2 = math.cos(th), math.sin(th)
            p[0], p[1] = P.m_cx + r * c, P.m_cy + r * sn2
            v[0], v[1] = -r * thd * sn2, r * thd * c
            a[0] = -r * thdd * sn2 - r * thd * thd * c
            a[1] = r * thdd * c - r * thd * thd * sn2
        else:
            cp, sp, L = math.cos(P.m_psi), math.sin(P.m_psi), P.m_alat
            p[0] = P.m_cx + P.m_slot * cp - L * w0 * sp
            p[1] = P.m_cy + P.m_slot * sp + L * w0 * cp
            v[0], v[1] = -L * w1 * sp, L * w1 * cp
            a[0], a[1] = -L * w2 * sp, L * w2 * cp
        return p, v, a

    def check(self):
        P = self.p
        if P.m_h + P.m_az > P.h_max - 0.1 or P.m_h - P.m_az < 0.2:
            return False
        for i in range(21):
            p, _, _ = self.eval(self.t_end() * i / 20.0)
            if abs(p[0]) > P.fence_xy - 0.1 or abs(p[1]) > P.fence_xy - 0.1:
                return False
        if int(P.m_type) == 1 and (P.m_r < 0.05 or P.m_speed <= 0):
            return False
        return True


OFF, IDLE, RAMP, CLIMB, HOLD, MISSION, STREAM, LAND, LANDED, KILLED = range(10)
STATE_NAMES = ["OFF", "IDLE", "RAMP", "CLIMB", "HOLD", "MISSION", "STREAM", "LAND", "LANDED", "KILLED"]
FAULT_FENCE, FAULT_CEILING, FAULT_BLIND, FAULT_TILT, FAULT_RAMP, FAULT_BATTERY = 1, 2, 4, 8, 16, 32


@dataclass
class ElqIn:
    t: float
    roll: float
    pitch: float
    yaw: float
    acc_up: float = 0.0
    baro_m: Optional[float] = None
    armed: bool = True
    enable: bool = True
    battery_crit: bool = False
    host_rc: tuple = (1500, 1500, 1000, 1500)


@dataclass
class ElqOut:
    active: bool = False
    rc: tuple = (1500, 1500, 1000, 1500)
    disarm: bool = False


class AxisLQR:
    def __init__(self, dt, k=0.0096, tau=0.11, drag=0.05, u_delay=0.06,
                 q=(400.0, 2500.0, 100.0, 1.0), r=1.0 / 60.0 ** 2,
                 l_p=0.35, l_v=2.5, u_lim=120.0, i_lim=0.3,
                 l_b=0.0, b_lim=1.0):
        self.dt, self.k, self.tau, self.drag = dt, k, tau, drag
        self.u_lim, self.i_lim = u_lim, i_lim
        self.l_p, self.l_v = l_p, l_v
        self.l_b, self.b_lim = l_b, b_lim

        Ac = np.array([[0, 1, 0],
                       [0, -drag, 1],
                       [0, 0, -1 / tau]], dtype=float)
        Bc = np.array([[0], [0], [k / tau]], dtype=float)
        Ec = np.array([[0], [1], [0]], dtype=float)
        M = scipy.linalg.expm(
            np.block([[Ac, Bc, Ec], [np.zeros((2, 5))]]) * dt
        )
        self.Ad, self.Bd, self.Ed = M[:3, :3], M[:3, 3:4], M[:3, 4]

        A = np.block([
            [np.ones((1, 1)), np.array([[dt, 0, 0]])],
            [np.zeros((3, 1)), self.Ad]
        ])
        B = np.vstack([np.zeros((1, 1)), self.Bd])
        self.A_aug, self.B_aug = A, B
        self.q0, self.r = np.array(q, dtype=float), float(r)
        self.nd = max(0, int(round(u_delay / dt)))
        self.scale = 1.0
        self.set_scale(1.0)
        self.reset()

    def reset(self, p=0.0):
        self.x = np.array([p, 0.0, 0.0], dtype=float)
        self.i = 0.0
        self.b = getattr(self, "b", 0.0)
        self.u_q = collections.deque([0.0] * self.nd)
        self.hist = collections.deque(maxlen=60)
        self.started = False

    def measure(self, t_now, t_meas, p_meas):
        if not self.started:
            self.reset(p_meas)
            self.started = True
            self.hist.append((t_now, p_meas))
            return

        p_then = self.x[0]
        for t, p in reversed(self.hist):
            if t <= t_meas:
                p_then = p
                break

        residual = p_meas - p_then
        dp = self.l_p * residual
        self.x[0] += dp
        self.x[1] += self.l_v * residual

        if self.l_b:
            self.b = clampf(self.b + self.l_b * residual, -self.b_lim, self.b_lim)

        self.hist = collections.deque(
            ((t, p + dp) for t, p in self.hist), maxlen=self.hist.maxlen
        )

    def step(self, t_now, p_ref, v_ref=0.0, a_ref=0.0, integrate=True):
        ep = self.x[0] - p_ref
        ev = self.x[1] - v_ref
        ea = self.x[2] - a_ref
        if integrate:
            self.i = clampf(self.i + ep * self.dt, -self.i_lim, self.i_lim)

        u_ff = (a_ref + self.drag * v_ref - self.b) / self.k
        u = u_ff - float(self.K @ np.array([self.i, ep, ev, ea]))
        u = clampf(u, -self.u_lim, self.u_lim)

        self.u_q.append(u)
        u_applied = self.u_q.popleft() if self.nd else u
        self.x = self.Ad @ self.x + self.Bd.ravel() * u_applied + self.Ed * self.b
        self.hist.append((t_now, float(self.x[0])))
        return u

    def set_scale(self, scale):
        self.scale = float(scale)
        Q = np.diag(self.q0 * self.scale)
        R = np.array([[self.r]])
        P = scipy.linalg.solve_discrete_are(self.A_aug, self.B_aug, Q, R)
        self.K = np.linalg.solve(
            R + self.B_aug.T @ P @ self.B_aug,
            self.B_aug.T @ P @ self.A_aug
        ).ravel()

    def seed_integral(self, u_bias):
        if self.K[0]:
            self.i = clampf(-u_bias / self.K[0], -self.i_lim, self.i_lim)


class ElqController:
    def __init__(self, params=None):
        self.p = params or default_params()
        self.est = Estimator(self.p)
        self.mis = Mission(self.p)
        self.pq = []
        self.xy_last_meas = -1e9
        self._build_xy_lqr()
        self.reset_state()

    def _build_xy_lqr(self, preserve=False):
        old_axes = getattr(self, "xy_axes", None)
        p = self.p
        self.xy_axes = [
            AxisLQR(
                DT, k=p.xy_k, tau=p.xy_tau, drag=p.xy_drag,
                u_delay=p.xy_u_delay, q=p.xy_lqr_q, r=p.xy_lqr_r,
                l_p=p.xy_lqr_lp, l_v=p.xy_lqr_lv,
                u_lim=p.xy_u_lim, i_lim=p.xy_i_lim,
                l_b=p.xy_lqr_lb, b_lim=p.xy_lqr_b_lim
            )
            for _ in range(2)
        ]
        for axis in self.xy_axes:
            axis.set_scale(p.xy_lqr_scale)

        if preserve and old_axes:
            for new_axis, old_axis in zip(self.xy_axes, old_axes):
                new_axis.x = old_axis.x.copy()
                new_axis.i = old_axis.i
                new_axis.b = old_axis.b
                new_axis.u_q = collections.deque(old_axis.u_q, maxlen=old_axis.u_q.maxlen)
                new_axis.hist = collections.deque(old_axis.hist, maxlen=old_axis.hist.maxlen)
                new_axis.started = old_axis.started

    def push_pose(self, t_cap, x, y, h, yaw=None, t_rx=None):
        self.pq.append(Pose(t_cap, x, y, h, yaw))
        if len(self.pq) > 12:
            self.pq.pop(0)
        self.cam_h, self.cam_t = h, (t_rx if t_rx is not None else t_cap)
        if yaw is not None:
            self.cam_yaw, self.cam_yaw_t, self.cam_yaw_ok = yaw, self.cam_t, True

    def command(self, cmd, t0=None):
        self.cmd = cmd
        self.cmd_new = True
        if cmd == "start":
            self.t0 = t0
            self.t0_valid = True

    def set_stream(self, t, p, v):
        self.sp_t, self.sp_p, self.sp_v, self.sp_valid = t, list(p), list(v), True

    def set_param(self, **kw):
        for k, v in kw.items():
            self.p[k] = v
        self.est.build()
        self._build_xy_lqr(preserve=True)

    def reset_state(self):
        self.st = OFF
        self.fault = 0
        self.t_tick = None
        self.xy_last_meas = -1e9
        self.t_state = 0.0
        self.ref = [0.0] * 3
        self.ref_v = [0.0] * 3
        self.ref_a = [0.0] * 3
        self.hold = [0.0] * 3
        self.integ = [0.0] * 3
        self.a_mod = [0.0] * 3
        self.a_meas_f = [0.0, 0.0]
        self.bz = 0.0
        self.hover = self.p.hover_nom
        self.k_z = self.p.z_kfac / (self.hover - 1000.0)
        self.thr = 1000.0
        self.ramp_thr = 0.0
        self.sat_xy = self.sat_z = False
        self.xy_lim = 0.0
        self.div_t = self.touch_t = self.nolift_t = 0.0
        self.disarm_req = False
        self.cmd, self.cmd_new, self.t0, self.t0_valid = None, False, 0.0, False
        self.sp_valid, self.sp_t, self.sp_p, self.sp_v = False, 0.0, [0] * 3, [0] * 3
        self.cam_h = self.cam_t = self.cam_yaw = self.cam_yaw_t = 0.0
        self.cam_yaw_ok = False
        self.top_on = self.top_done = False
        self.top_t = self.top_sum = 0.0
        self.top_n = 0
        self.thr_slewed = 1000.0
        self.slew_on = False
        self.yh_ref = self.yh_i = self.yh_out = 0.0
        self.yh_ref_ok = False
        self.uf = {}
        self.us = None
        self.u_xy = [0.0, 0.0]
        self.rc = [1500, 1500, 1000, 1500]
        self.mv_init = False
        self.mv_c = None
        self.mv_t0 = 0.0
        self.mis_tau = 0.0
        self.acc_sum, self.acc_n = 0.0, 0
        self.baro_pending = None
        self.az_f = 0.0
        self.last_out = ElqOut()

    def go(self, st):
        if self.st == st:
            return
        self.st = st
        self.t_state = self.t_tick
        self.touch_t = 0.0
        if st == LAND:
            self.hold[0], self.hold[1] = self.ref[0], self.ref[1]
            self.ref_v[0] = self.ref_v[1] = self.ref_a[0] = self.ref_a[1] = 0.0
        if st == HOLD:
            self.hold = list(self.ref)
        if st == MISSION:
            self.mv_init = False

    def st_time(self):
        return self.t_tick - self.t_state

    def control_reset(self, hover):
        self.integ = [0.0] * 3
        self.a_mod = [0.0] * 3
        self.a_meas_f = [0.0, 0.0]
        self.bz = 0.0
        self.hover = hover
        self.k_z = self.p.z_kfac / max(200.0, hover - 1000.0)
        self.u_xy = [0.0, 0.0]
        self.uf = {}

    def set_ref_point(self, pt):
        for i in range(3):
            self.ref[i], self.ref_v[i], self.ref_a[i] = pt[i], 0.0, 0.0

    def profile(self, ax, target, vmax, amax):
        d = target - self.ref[ax]
        vdes = (1.0 if d > 0 else -1.0) * min(vmax, math.sqrt(2 * amax * abs(d)))
        if abs(d) < 1e-4:
            vdes = 0.0
        dv = clampf(vdes - self.ref_v[ax], -amax * DT, amax * DT)
        self.ref_v[ax] += dv
        self.ref_a[ax] = dv / DT
        self.ref[ax] += self.ref_v[ax] * DT

    def update(self, inp: ElqIn) -> ElqOut:
        self.acc_sum += inp.acc_up
        self.acc_n += 1
        self.roll_last, self.pitch_last, self.yaw_last = inp.roll, inp.pitch, inp.yaw
        self.est._yaw_last = inp.yaw
        if inp.baro_m is not None:
            self.baro_pending = inp.baro_m
        if self.t_tick is None:
            self.t_tick = inp.t
        out = None
        if inp.t - self.t_tick >= DT - 1e-9:
            n = min(5, int(round((inp.t - self.t_tick) / DT)))
            if inp.t - self.t_tick > 5 * DT:
                self.t_tick = inp.t - 5 * DT
                n = 5
            az = self.acc_sum / self.acc_n if self.acc_n else 0.0
            E = self.est
            pc = clampf(inp.pitch, -0.8, 0.8)
            rc_ = clampf(inp.roll, -0.8, 0.8)
            ba = E.hist[-1].sz[2] if E.hist else 0.0
            fz = G0 + (clampf(az - ba, -3.0, 3.0) if E.hist else 0.0)
            af, ar = fz * math.tan(pc), fz * math.tan(rc_)
            for k in range(max(n, 1)):
                self.t_tick += DT
                if E.hist:
                    e = Hist(t=self.t_tick, af=af, ar=ar, az=az, yaw=inp.yaw)
                    if k == 0 and self.baro_pending is not None:
                        e.baro = self.baro_pending
                    if self.st in (OFF, IDLE, LANDED, KILLED):
                        e.mf |= 4
                    elif self.st == RAMP:
                        e.mf |= 8
                    elif self.st == CLIMB and E.hist[-1].sz[0] < 0.15:
                        e.mf |= 16
                    E.step(E.hist[-1], e)
                    E.hist.append(e)
                    if len(E.hist) > HIST:
                        E.hist.pop(0)
                if k == 0:
                    self.baro_pending = None
                    ground = self.st in (OFF, IDLE, LANDED, KILLED)
                    poses, self.pq = self.pq, []
                    E.fuse(poses, self.t_tick, ground)
                    for pose in poses:
                        age = self.t_tick - pose.t_cap
                        if (pose.t_cap > self.xy_last_meas and
                                -0.05 <= age <= self.p.kf_max_age):
                            self.xy_axes[0].measure(self.t_tick, pose.t_cap, pose.x)
                            self.xy_axes[1].measure(self.t_tick, pose.t_cap, pose.y)
                            self.xy_last_meas = pose.t_cap
                if E.hist:
                    out = self.control_tick(inp)
            self.acc_sum, self.acc_n = 0.0, 0
        if out is None:
            out = ElqOut(active=self.st != OFF and bool(self.est.hist), rc=tuple(self.rc), disarm=self.disarm_req)
        if not self.est.hist:
            out = ElqOut()
        if not out.active:
            out.rc = tuple(inp.host_rc)
        self.last_out = out
        return out

    def lqr(self, e, xy_on, z_on, int_xy, int_z):
        p = self.p
        h = e.sz[0]
        ax_m, ay_m = Estimator.world_acc(e.af, e.ar, self.est.hdg(e))
        al = 1.0 - math.exp(-2 * PI * p.xy_a_lpf_hz * DT)
        self.a_meas_f[0] += al * (ax_m - self.a_meas_f[0])
        self.a_meas_f[1] += al * (ay_m - self.a_meas_f[1])
        u = [0.0, 0.0]
        fw_law = p.xy_law_fw > 0.5
        if xy_on and fw_law:
            integrate_xy = bool(int_xy and h > p.xy_int_above and not self.sat_xy)
            Kxy = (p.xy_K_i, p.xy_K_p, p.xy_K_v, p.xy_K_a)
            for k, s in enumerate((e.sx, e.sy)):
                a = self.a_meas_f[k] if p.xy_a_src > 0.5 else self.a_mod[k]
                a_t = self.ref_a[k] + p.xy_drag * self.ref_v[k] - s[2]
                ep, ev, ea = s[0] - self.ref[k], s[1] - self.ref_v[k], a - a_t
                acmd = a_t - (Kxy[0] * self.integ[k] + Kxy[1] * ep + Kxy[2] * ev + Kxy[3] * ea)
                u[k] = acmd / p.xy_k
                if integrate_xy:
                    self.integ[k] = clampf(self.integ[k] + ep * DT, -p.xy_i_lim, p.xy_i_lim)
        elif xy_on:
            integrate_xy = bool(int_xy and h > p.xy_int_above and not self.sat_xy)
            for k in range(2):
                u[k] = self.xy_axes[k].step(
                    self.t_tick, self.ref[k], self.ref_v[k], self.ref_a[k],
                    integrate=integrate_xy
                )
                self.a_mod[k] = self.xy_axes[k].x[2]
                self.integ[k] = self.xy_axes[k].i
        d = self.est.hdg(e)
        c, sn = math.cos(d), math.sin(d)
        L = min(self.xy_lim, p.xy_u_lim) if self.xy_lim > 0 else p.xy_u_lim
        fwd = u[0] * c + u[1] * sn + p.trim_pitch
        rgt = -u[0] * sn + u[1] * c + p.trim_roll
        self.sat_xy = abs(fwd) > L or abs(rgt) > L
        fwd, rgt = clampf(fwd, -L, L), clampf(rgt, -L, L)
        if "xy" not in self.uf:
            self.uf["xy"] = [fwd, rgt]
        a_ = lpf_a(p.u_lpf_hz)
        self.uf["xy"][0] += a_ * (fwd - self.uf["xy"][0])
        self.uf["xy"][1] += a_ * (rgt - self.uf["xy"][1])
        fwd, rgt = self.uf["xy"]
        if p.u_slew > 0:
            if self.us is None:
                self.us = [fwd, rgt]
            stp = p.u_slew * DT
            self.us = [clampf(fwd, self.us[0] - stp, self.us[0] + stp), clampf(rgt, self.us[1] - stp, self.us[1] + stp)]
            fwd, rgt = self.us
        else:
            self.us = None
        cf, cr = fwd - p.trim_pitch, rgt - p.trim_roll
        self.u_xy = [cf * c - cr * sn, cf * sn + cr * c]
        if fw_law:
            for k in range(2):
                self.a_mod[k] += DT / p.xy_tau * (p.xy_k * self.u_xy[k] - self.a_mod[k])
        pitch_rc, roll_rc, thr_rc = 1500.0 + fwd, 1500.0 + rgt, None
        if not z_on:
            return roll_rc, pitch_rc, thr_rc
        Kz = (p.z_K_i, p.z_K_p, p.z_K_v, p.z_K_a)
        if h > 0.08 and p.z_lb > 0:
            a_true = e.az - e.sz[2]
            bm = a_true - (self.a_mod[2] - p.z_drag * e.sz[1])
            self.bz = clampf(self.bz + p.z_lb * DT * (bm - self.bz), -p.z_b_lim, p.z_b_lim)
        a_t = self.ref_a[2] + p.z_drag * self.ref_v[2] - self.bz
        ep, ev, ea = h - self.ref[2], e.sz[1] - self.ref_v[2], self.a_mod[2] - a_t
        acmd = a_t - (Kz[0] * self.integ[2] + Kz[1] * ep + Kz[2] * ev + Kz[3] * ea)
        thr = self.hover + acmd / self.k_z
        self.sat_z = thr < p.z_thr_min or thr > p.z_thr_max
        thr = clampf(thr, p.z_thr_min, p.z_thr_max)
        if self.slew_on:
            stp = p.to_slew * DT
            ts = clampf(thr, self.thr_slewed - stp, self.thr_slewed + stp)
            if ts != thr:
                self.sat_z = True
            thr = ts
        self.thr_slewed = thr
        if "thr" not in self.uf:
            self.uf["thr"] = thr
        self.uf["thr"] += lpf_a(p.thr_lpf_hz) * (thr - self.uf["thr"])
        thr = self.uf["thr"]
        if int_z and h > p.z_int_above:
            ni = clampf(self.integ[2] + ep * DT, -p.z_i_lim, p.z_i_lim)
            hi, lo = thr >= p.z_thr_max, thr <= p.z_thr_min
            if not self.sat_z or (hi and ni > self.integ[2]) or (lo and ni < self.integ[2]):
                self.integ[2] = ni
        self.a_mod[2] += DT / p.z_tau * (self.k_z * (thr - self.hover) - self.a_mod[2])
        return roll_rc, pitch_rc, thr

    def control_tick(self, inp: ElqIn) -> ElqOut:
        p, E = self.p, self.est
        e = E.at(0)
        h = e.sz[0]
        pose_age = (self.t_tick - E.t_last_pose) if E.have_pose else 99.0
        enabled = inp.armed and inp.enable and p.xy_K_p > 0 and p.z_K_p > 0
        roll, pitch, thr, yaw = 1500.0, 1500.0, 1000.0, 1500.0
        xy_on = z_on = False
        ixy = iz = False
        self.disarm_req = False

        if not inp.armed:
            self.go(OFF)
            self.fault = 0
        elif not enabled:
            if self.st != OFF:
                self.go(OFF)
        elif self.st == OFF and E.have_pose and pose_age < 0.3:
            if h > 0.15 and inp.host_rc[2] > 1300:
                self.control_reset(float(inp.host_rc[2]))
                self.set_ref_point([e.sx[0], e.sy[0], h])
                self.go(HOLD)
            else:
                self.control_reset(p.hover_nom)
                self.go(IDLE)

        if self.cmd_new:
            self.cmd_new = False
            c = self.cmd
            if c == "kill" and self.st != OFF:
                self.go(KILLED)
            elif (c == "takeoff" and self.st == IDLE and E.have_pose and pose_age < 0.3 and abs(e.sx[1]) < 0.15
                  and abs(e.sy[1]) < 0.15 and abs(e.sz[1]) < 0.15 and E.gate_xy == 0 and E.gate_z == 0):
                self.control_reset(p.hover_nom)
                e.sx[2] = e.sy[2] = 0.0
                self.top_done = self.top_on = False
                self.slew_on = False
                self.yh_ref_ok = False
                self.yh_i = self.yh_out = 0.0
                if self.cam_yaw_ok and self.t_tick - self.cam_yaw_t < p.yh_fresh_s:
                    self.yh_ref, self.yh_ref_ok = self.cam_yaw, True
                self.set_ref_point([e.sx[0], e.sy[0], h])
                self.hold[0], self.hold[1] = e.sx[0], e.sy[0]
                self.ramp_thr = p.to_thr_start
                self.nolift_t = self.div_t = 0.0
                self.go(RAMP)
            elif c == "land" and RAMP <= self.st <= STREAM:
                self.go(LAND)
            elif c == "hold" and self.st in (MISSION, STREAM, HOLD):
                self.go(HOLD)
            elif c == "start" and self.st in (HOLD, MISSION) and self.t0_valid and self.mis.check():
                if self.t_tick - self.t0 < -1.0:
                    self.st = HOLD
                    self.go(MISSION)
            elif c == "stream" and self.st in (HOLD, MISSION):
                self.go(STREAM)

        if RAMP <= self.st <= STREAM:
            if pose_age > p.blind_land_s:
                self.fault |= FAULT_BLIND
                self.go(LAND)
            if h > p.h_max:
                self.fault |= FAULT_CEILING
                self.go(LAND)
            if abs(e.sx[0]) > p.fence_xy or abs(e.sy[0]) > p.fence_xy:
                self.fault |= FAULT_FENCE
                self.go(LAND)
            if inp.battery_crit:
                self.fault |= FAULT_BATTERY
                self.go(LAND)
        if IDLE <= self.st <= LAND and (abs(inp.roll) > p.tilt_kill_deg * DEG or abs(inp.pitch) > p.tilt_kill_deg * DEG):
            self.fault |= FAULT_TILT
            self.go(KILLED)
        if CLIMB <= self.st <= STREAM:
            self.nolift_t = self.nolift_t + DT if (self.thr >= p.z_thr_max - 1 and h < 0.15) else 0.0
            if self.nolift_t > 2.0:
                self.fault |= FAULT_RAMP
                self.go(LANDED)
        if CLIMB <= self.st <= STREAM and not pose_age > 0.5:
            dx, dy = e.sx[0] - self.ref[0], e.sy[0] - self.ref[1]
            self.div_t = self.div_t + DT if (dx * dx + dy * dy > 0.09 and self.sat_xy) else 0.0
            if self.div_t > 0.5:
                self.fault |= FAULT_FENCE
                self.go(KILLED if h < 0.3 else LAND)
        if CLIMB <= self.st <= STREAM and h > self.ref[2] + p.to_ceiling_over:
            self.fault |= FAULT_CEILING
            self.go(LAND)

        blind = pose_age > 0.5
        st = self.st
        if st == IDLE:
            thr = 1000.0
        elif st == RAMP:
            self.ramp_thr += p.to_ramp * DT
            thr = self.ramp_thr
            lift_cam = (self.t_tick - self.cam_t) < 0.3 and self.cam_h > p.to_liftoff_h
            if lift_cam:
                self.control_reset(self.ramp_thr)
                self.ref[2], self.ref_v[2] = max(h, 0.0), 0.0
                self.thr_slewed = self.ramp_thr
                self.slew_on = True
                self.go(CLIMB)
            elif self.ramp_thr > p.to_hover_max:
                self.fault |= FAULT_RAMP
                self.go(LANDED)
            self.xy_lim = p.to_xy_lim
            rl, pt, _ = self.lqr(e, True, False, False, False)
            self.xy_lim = 0.0
            roll, pitch, thr = rl, pt, self.ramp_thr
        elif st == CLIMB:
            if h < 0.15:
                self.xy_lim = p.to_xy_lim
            self.profile(0, self.hold[0], 0.3, 0.3)
            self.profile(1, self.hold[1], 0.3, 0.3)
            self.profile(2, p.to_h, p.to_climb_fast_v if h < p.to_fast_until else p.to_climb_v, p.to_climb_a)
            xy_on = z_on = True
            ixy, iz = h >= 0.15, True
            if abs(self.ref[2] - p.to_h) < 0.005 and abs(self.ref_v[2]) < 0.01:
                self.go(HOLD)
                self.top_on, self.top_t, self.top_sum, self.top_n = True, 0.0, 0.0, 0
            elif self.st_time() > p.to_max_s:
                self.fault |= FAULT_RAMP
                self.go(LAND)
        elif st == HOLD:
            self.set_ref_point(self.hold)
            xy_on = z_on = True
            ixy = iz = not blind
        elif st == MISSION:
            tau = self.t_tick - self.t0
            self.mis_tau = tau
            if blind and p.blind_mode > 0.5:
                self.go(HOLD)
                self.set_ref_point(self.hold)
            elif tau < 0:
                if not self.mv_init:
                    pp, vv, aa = self.mis.eval(0.0)
                    T = -tau
                    self.mv_c = [quintic(self.ref[i], 0, 0, pp[i], vv[i], aa[i], T) for i in range(3)]
                    self.mv_t0, self.mv_init = tau, True
                t = tau - self.mv_t0
                for i in range(3):
                    self.ref[i], self.ref_v[i], self.ref_a[i] = qeval(self.mv_c[i], t)
            else:
                pp, vv, aa = self.mis.eval(tau)
                if tau > self.mis.t_end():
                    vv, aa = [0.0] * 3, [0.0] * 3
                self.ref, self.ref_v, self.ref_a = list(pp), list(vv), list(aa)
            xy_on = z_on = True
            ixy = iz = not blind
        elif st == STREAM:
            age = self.t_tick - self.sp_t
            if self.sp_valid and age < p.stream_timeout:
                for i in range(3):
                    self.ref[i] = self.sp_p[i] + self.sp_v[i] * age
                    self.ref_v[i], self.ref_a[i] = self.sp_v[i], 0.0
                self.hold = list(self.ref)
            else:
                self.set_ref_point(self.hold)
            xy_on = z_on = True
            ixy = iz = not blind
        elif st == LAND:
            if blind:
                self.hold[0], self.hold[1] = e.sx[0], e.sy[0]
                self.xy_lim = 40.0
            self.ref[0], self.ref[1] = self.hold[0], self.hold[1]
            self.ref_v[0] = self.ref_v[1] = self.ref_a[0] = self.ref_a[1] = 0.0
            self.profile(2, -0.3, p.land_v, 0.5)
            xy_on = z_on = True
            low = h < p.land_touch_h
            stuck = self.thr <= p.z_thr_min + 1 and abs(e.sz[1]) < 0.05 and self.ref[2] < h - 0.1
            self.touch_t = self.touch_t + DT if (low or stuck) else 0.0
            if self.touch_t > (0.3 if low else 0.6):
                self.go(LANDED)
        elif st == LANDED:
            thr = 1000.0
            if self.st_time() > 0.5:
                self.disarm_req = True
        elif st == KILLED:
            thr = 1000.0
            self.disarm_req = True

        if xy_on or z_on:
            rl, pt, tz = self.lqr(e, xy_on, z_on, ixy, iz)
            self.xy_lim = 0.0
            roll, pitch = rl, pt
            if z_on:
                thr = tz
        if not z_on:
            self.thr_slewed = thr
        if self.top_on and not self.top_done and self.st in (HOLD, MISSION):
            self.top_t += DT
            if self.top_t > 0.5 * p.to_hold_s:
                self.top_sum += thr
                self.top_n += 1
            if self.top_t >= p.to_hold_s:
                if self.top_n > 10:
                    nh = self.top_sum / self.top_n
                    self.bz = clampf(self.bz + (nh - self.hover) * self.k_z, -p.z_b_lim, p.z_b_lim)
                    self.hover = nh
                self.top_done = True
        self.thr = thr

        if p.yh_on > 0.5 and RAMP <= self.st <= LAND and self.yh_ref_ok:
            if self.cam_yaw_ok and self.t_tick - self.cam_yaw_t < p.yh_fresh_s:
                yref = self.yh_ref
                ed = wrap_pi(yref - self.cam_yaw) / DEG
                kp = p.yh_bw / p.yh_k if p.yh_bw > 0 else p.yh_kp
                ki = p.yh_bw ** 2 / (4 * p.yh_k) if p.yh_bw > 0 else p.yh_ki
                slip = p.yh_slip * min(p.yh_max / max(kp, 1e-3), 170.0)
                if p.yh_slip > 0 and abs(ed) > slip:
                    sl = (abs(ed) - slip) * (1.0 if ed > 0 else -1.0)
                    self.yh_ref = wrap_pi(self.yh_ref - sl * DEG)
                    ed -= sl
                ed = 0.0 if abs(ed) < p.yh_db else ed - math.copysign(p.yh_db, ed)
                self.yh_i = clampf(self.yh_i + ki * ed * DT, -p.yh_i_max, p.yh_i_max)
                self.yh_out = clampf(p.yh_sign * (kp * ed + self.yh_i), -p.yh_max, p.yh_max)
            else:
                self.yh_out = 0.0
            k = 1.0
            if p.yh_thr_band > 0:
                k = clampf((p.z_thr_max - self.thr) / p.yh_thr_band, 0.0, 1.0)
            if p.yh_h_drop > 0 and e.sz[0] < self.ref[2] - p.yh_h_drop:
                k = 0.0
            if k < 1.0:
                self.yh_i *= 0.98 + 0.02 * k
            self.yh_out *= k
            if "yaw" not in self.uf:
                self.uf["yaw"] = self.yh_out
            self.uf["yaw"] += lpf_a(p.yh_lpf_hz) * (self.yh_out - self.uf["yaw"])
            yaw = 1500.0 + self.uf["yaw"]
        else:
            self.yh_out = 0.0
            self.uf.pop("yaw", None)

        rc = (int(round(clampf(roll, 1000, 2000))), int(round(clampf(pitch, 1000, 2000))),
              int(round(clampf(thr, 1000, 2000))), int(round(clampf(yaw, 1000, 2000))))
        self.rc = list(rc)
        return ElqOut(active=self.st != OFF, rc=rc, disarm=self.disarm_req)

    def debug(self):
        e = self.est.at(0) if self.est.hist else None
        return dict(state=STATE_NAMES[self.st], fault=self.fault, rc=tuple(self.rc),
                    est=None if e is None else (e.sx[0], e.sy[0], e.sz[0]),
                    vel=None if e is None else (e.sx[1], e.sy[1], e.sz[1]),
                    bias_xy=None if e is None else (e.sx[2], e.sy[2]), bz=self.bz,
                    ref=tuple(self.ref), hover=self.hover, integ=tuple(self.integ))


def enu_to_ctrl(x, y, yaw):
    return x, -y, -yaw


def ctrl_to_enu(x, y, yaw):
    return x, -y, -yaw


def tilt_from_quat(qx, qy, qz, qw):
    R = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    yaw_enu = math.atan2(R[1, 0], R[0, 0])
    zb = R[:, 2]
    fwd = np.array([math.cos(yaw_enu), math.sin(yaw_enu)])
    right = np.array([math.sin(yaw_enu), -math.cos(yaw_enu)])
    pitch = math.atan2(float(zb[:2] @ fwd), float(zb[2]))
    roll = math.atan2(float(zb[:2] @ right), float(zb[2]))
    return roll, pitch, -yaw_enu, R


def acc_up_from_imu(R, f_body):
    return float((R @ np.asarray(f_body))[2] - G0)


class RcToAttitude:
    def __init__(self, prm, sim_hover_rc=1650.0, yaw_gain=1.0):
        self.p, self.hov, self.yaw_gain = prm, sim_hover_rc, yaw_gain

    def __call__(self, rc):
        p = self.p
        roll = math.atan(p.xy_k * (rc[0] - 1500) / G0)
        pitch = math.atan(p.xy_k * (rc[1] - 1500) / G0)
        yaw_rate_ctrl = p.yh_k * (rc[3] - 1500) * DEG * self.yaw_gain
        kz = p.z_kfac / (self.hov - 1000.0)
        thrust = max(0.0, G0 + kz * (rc[2] - self.hov)) if rc[2] > 1000 else 0.0
        return roll, pitch, -yaw_rate_ctrl, thrust


if __name__ == "__main__":
    prm = default_params(m_type=2.0, m_dur=40.0, m_h=1.0, m_az=0.12, m_alat=0.2, m_cx=0.0, m_cy=0.0, m_psi=0.0)
    ctl = ElqController(prm)
    att = RcToAttitude(prm, sim_hover_rc=1650.0)
    dt = 0.002
    t = 0.0
    px = py = pz = vx = vy = vz = 0.0
    roll = pitch = 0.0
    yaw = 0.0
    ctl.push_pose(0, 0, 0, 0, yaw)
    started = False
    az = 0.0
    while t < 70.0:
        if int(t / dt) % int(round(1 / 30 / dt)) == 0 and t > 0.06:
            ctl.push_pose(t - 0.06, px, py, pz, yaw, t_rx=t)
        out = ctl.update(ElqIn(t=t, roll=roll, pitch=pitch, yaw=yaw, acc_up=az + 0.3 * vz, host_rc=(1500, 1500, 1000, 1500)))
        if t > 1.0 and ctl.st == IDLE and ctl.cmd is None:
            ctl.command("takeoff")
        if ctl.st == HOLD and ctl.top_done and not started:
            ctl.command("start", t0=t + 8.0)
            started = True
        r_c, p_c, yr, thrust = att(out.rc) if out.active else (0, 0, 0, 0)
        roll += dt / prm.xy_tau * (r_c - roll)
        pitch += dt / prm.xy_tau * (p_c - pitch)
        ax_b = G0 * math.tan(pitch)
        ay_b = G0 * math.tan(roll)
        ax = ax_b * math.cos(yaw) - ay_b * math.sin(yaw) - 0.05 * vx
        ay = ax_b * math.sin(yaw) + ay_b * math.cos(yaw) - 0.05 * vy
        az = (thrust - G0 if out.active and thrust > 0 else 0.0) - 0.3 * vz
        if pz <= 0 and az < 0 and vz <= 0:
            az, vz = 0.0, 0.0
        vx += ax * dt; vy += ay * dt; vz += az * dt
        px += vx * dt; py += vy * dt; pz = max(0.0, pz + vz * dt)
        t += dt
        if int(t / 5) != int((t - dt) / 5) and t < 75:
            d = ctl.debug()
            print(f"t={t:5.1f} {d['state']:8s} pos=({px:+.2f},{py:+.2f},{pz:.2f}) ref=({d['ref'][0]:+.2f},{d['ref'][1]:+.2f},{d['ref'][2]:.2f}) rc={d['rc']} f={d['fault']}")