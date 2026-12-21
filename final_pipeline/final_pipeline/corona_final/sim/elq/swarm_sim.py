#!/usr/bin/env python3
import argparse
import ctypes
import json
import math
import os
import sys
import time
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'swarm'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'control'))
import elq_mission as mission
import elq_msp as proto

LQR_DIR = os.path.join(HERE, '..', 'ros', 'pluto_control', 'lqr_dob')
G = 9.80665
DT = 0.002
FC_EVERY = 2


DEFAULT = dict(
    n=4, formation='circle', seed=1, method='onboard',
    cam_fps=55.0, cam_lat_med=0.113, cam_lat_p95=0.130, cam_sig_xy=0.004, cam_sig_z=0.006, cam_drop=0.02,
    cam_jump_rate=0.0, cam_jump_m=0.5,
    wifi_base=0.003, wifi_jit=0.004, stall_rate=3.0, stall_med=0.25, stall_sig=0.8, stall_max=2.5, stall_common=0.3,
    slow_extra=0.0, slow_dir='up', two_way=True, stat_hz=10.0, rc_hz_onboard=10.0, latest_value=True, fc_cmds_per_tick=(1, 8),
    stall_drop=0.0,
    gain_err=0.15, trim_deg=1.0, att_tau=0.11, att_delay=0.012, yaw_drift_dps=2.0, yaw_imb=(500, 300, 450, 320, 400, 400),
    hover0=(1640, 1610, 1700, 1620, 1650, 1650), sag_rc_s=0.6, kz_err=0.10, thr_tau=0.05, thr_delay=0.01,
    gust=0.04, gust_per_drone=0.02, gust_z=0.07, downwash=2.5,
    acc_bias=0.25, acc_noise=0.8, baro_noise=0.12, baro_rw=0.03, baro_step_rate=0.5, baro_step=0.25, tof=(False, False, True, False, False, False),
    height=1.0, radius=0.5, speed=0.08, laps=1.0, amp=0.12, freq=0.14, spacing=0.6, line_dur=40.0,
    events=(),
    params={},
    lap_rate=43.0,
    t_end_pad=6.0,
    yaw_err_deg=0.0,
    cam_yaw='true',
)


def lognorm_from_med_p95(rng, med, p95, size=None):
    sig = math.log(p95 / med) / 1.645
    return med * np.exp(sig * rng.standard_normal(size))



class Link:

    def __init__(self, rng, cfg, common_stalls, extra=0.0):
        self.rng, self.c, self.extra = rng, cfg, extra
        self.q = deque()
        self.last_deliver = 0.0
        T = 400.0
        n = rng.poisson(cfg['stall_rate'] / 60.0 * T)
        st = np.sort(rng.uniform(0, T, n))
        dur = np.minimum(lognorm_from_med_p95(rng, cfg['stall_med'], cfg['stall_med'] * math.exp(1.645 * cfg['stall_sig']), n), cfg['stall_max'])
        own = [(a, a + d) for a, d in zip(st, dur) if rng.random() > cfg['stall_common']]
        self.stalls = sorted(own + list(common_stalls))

    def stall_end(self, t):
        for a, b in self.stalls:
            if a <= t < b:
                return b
            if a > t:
                break
        return None

    def send(self, t, payload, latest_value=False):
        if latest_value and len(self.q) >= 6 and payload[0] != 'stat':
            return
        d = self.c['wifi_base'] + self.rng.exponential(self.c['wifi_jit']) + self.extra
        td = t + d
        e = self.stall_end(td)
        if e is not None:
            if self.c['stall_drop'] > 0 and self.rng.random() < self.c['stall_drop']:
                return
            td = e + 0.001
        td = max(td, self.last_deliver + 0.0002)
        self.last_deliver = td
        self.q.append((td, payload))

    def recv(self, t):
        out = []
        while self.q and self.q[0][0] <= t:
            out.append(self.q.popleft())
        return out



class Plant:
    def __init__(self, rng, cfg, n, spots):
        self.rng, self.c, self.n = rng, cfg, n
        self.p = np.zeros((n, 3)); self.p[:, :2] = spots
        self.v = np.zeros((n, 3))
        self.tilt = np.zeros((n, 2))
        self.yaw = rng.uniform(-0.3, 0.3, n)
        self.aT = np.zeros(n)
        self.k_gain = 1 + cfg['gain_err'] * rng.uniform(-1, 1, n)
        self.trim = np.radians(cfg['trim_deg']) * rng.uniform(-1, 1, (n, 2))
        self.yaw_rate = np.radians(cfg['yaw_drift_dps']) * rng.uniform(-1, 1, n)
        self.hover0 = np.array(cfg['hover0'][:n], float)
        self.yaw_imb = np.array(cfg['yaw_imb'][:n], float)
        self.kz_gain = 1 + cfg['kz_err'] * rng.uniform(-1, 1, n)
        self.t_air = np.zeros(n)
        self.gust = np.zeros((n, 3))
        nd_att = max(1, int(round(cfg['att_delay'] / DT)))
        nd_thr = max(1, int(round(cfg['thr_delay'] / DT)))
        self.stick_q = deque([np.zeros((n, 2))] * nd_att)
        self.thr_q = deque([np.full(n, 1000.0)] * nd_thr)
        self.armed = np.zeros(n, bool)
        self.crashed = np.zeros(n, bool)
        self.thr_eff = np.full(n, 1000.0)
        self.motor_sat = np.zeros(n)

    def hover(self):
        return self.hover0 + self.c['sag_rc_s'] * self.t_air

    def step(self, sticks, thr):
        c, n = self.c, self.n
        self.stick_q.append(sticks.copy()); s = self.stick_q.popleft()
        self.thr_q.append(thr.copy()); th = self.thr_q.popleft()
        k = 0.0096 * self.k_gain
        th_cmd = np.arctan(k[:, None] * s / G) + self.trim
        self.tilt += DT / c['att_tau'] * (th_cmd - self.tilt)
        self.yaw += self.yaw_rate * DT
        excess = np.maximum(0.0, th + self.yaw_imb / 4.0 - 2000.0)
        thr_eff = np.where(self.armed, th - excess, 1000.0)
        self.motor_sat = excess > 0
        self.thr_eff = thr_eff
        hov = self.hover()
        kz = G * 1.12 / np.maximum(300.0, hov - 1000.0) * self.kz_gain
        target = np.where(thr_eff > 1050, kz * (thr_eff - hov), -G)
        self.aT += DT / c['thr_tau'] * (target - self.aT)
        air = (self.p[:, 2] > 0.05) & ~self.crashed
        nair = int(air.sum())
        sig = c['gust'] + c['gust_per_drone'] * max(0, nair - 1)
        sig3 = np.array([sig, sig, sig * 0.7 + c['gust_z']])
        self.gust += -self.gust * DT / 0.5 + sig3 * math.sqrt(2 * DT / 0.5) * self.rng.standard_normal((n, 3))
        dw = np.zeros(n)
        for i in range(n):
            for j in range(n):
                if i != j and air[j]:
                    dz = self.p[j, 2] - self.p[i, 2]
                    r = np.hypot(*(self.p[j, :2] - self.p[i, :2]))
                    if dz > 0.05:
                        dw[i] -= c['downwash'] * math.exp(-(r / 0.18) ** 2) * min(1.0, 0.6 / dz)
        af = G * np.tan(self.tilt[:, 0]); ar = G * np.tan(self.tilt[:, 1])
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)
        acc = np.zeros((n, 3))
        acc[:, 0] = af * cy - ar * sy - 0.05 * self.v[:, 0] + self.gust[:, 0]
        acc[:, 1] = af * sy + ar * cy - 0.05 * self.v[:, 1] + self.gust[:, 1]
        ge = 1 + 0.08 * np.clip(1 - self.p[:, 2] / 0.15, 0, 1)
        acc[:, 2] = (self.aT + G) * ge * np.cos(self.tilt[:, 0]) * np.cos(self.tilt[:, 1]) - G - 0.3 * self.v[:, 2] + self.gust[:, 2] + dw
        on_ground = (self.p[:, 2] <= 0.0) & (acc[:, 2] <= 0)
        acc[on_ground] = 0.0
        self.v[on_ground] = 0.0
        self.v += acc * DT
        self.p += self.v * DT
        low = self.p[:, 2] < 0
        hard = low & (self.v[:, 2] < -1.2)
        self.crashed |= hard
        self.p[low, 2] = 0.0
        self.v[low] = 0.0
        self.t_air += np.where(self.p[:, 2] > 0.02, DT, 0.0)
        self.acc = acc
        self.acc[on_ground] = 0.0
        return acc



class ElqDrone:
    _libs = {}

    def __init__(self, i, params):
        path = os.path.join(HERE, 'build', f'libelq_{i}.so')
        lib = ctypes.CDLL(path, mode=ctypes.RTLD_LOCAL)
        lib.sim_update.argtypes = [ctypes.c_uint32] + [ctypes.c_float] * 5 + [ctypes.c_int, ctypes.c_float] + [ctypes.c_int] * 5 + \
            [ctypes.c_float, ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int16)]
        lib.sim_msp_in.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_uint32]
        lib.sim_msp_reply.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
        lib.sim_param_set.argtypes = [ctypes.c_int, ctypes.c_float]
        lib.sim_param_get.restype = ctypes.c_float
        lib.sim_debug.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib = lib
        lib.sim_init()
        for k, v in params.items():
            if lib.sim_param_set(proto.PIDX[k], float(v)) != 0:
                raise ValueError(f'param {k}={v} refused')
        self.host_rc = (ctypes.c_int16 * 4)(1500, 1500, 1000, 1500)
        self.out = (ctypes.c_int16 * 7)()
        self.dbg = (ctypes.c_float * 40)()

    def set_params(self, d):
        for k, v in d.items():
            if self.lib.sim_param_set(proto.PIDX[k], float(v)) != 0:
                raise ValueError(f'param {k}={v} refused')

    def update(self, t_us, roll, pitch, yaw, acc_up, baro, baro_new, tof, tof_new, armed, en, rx_ok, bcrit=0, vbat=4.0):
        self.lib.sim_update(t_us & 0xffffffff, roll, pitch, yaw, acc_up, baro, int(baro_new), tof, int(tof_new), int(armed), int(en),
                            int(rx_ok), int(bcrit), vbat, self.host_rc, self.out)
        return list(self.out)

    def msp_in(self, cmd, payload, t_rx_us):
        return self.lib.sim_msp_in(cmd, payload, len(payload), t_rx_us & 0xffffffff)

    def status(self):
        buf = ctypes.create_string_buffer(64)
        n = self.lib.sim_msp_reply(proto.MSP_ELQ_STATUS, b'', 0, buf, 64)
        return proto.decode_status(buf.raw[:n])

    def debug(self):
        self.lib.sim_debug(self.dbg)
        f = list(self.dbg)
        keys = ['state', 'fault', 'flags', 'ex', 'ey', 'ez', 'vx', 'vy', 'vz', 'bx', 'by', 'bz', 'ba', 'bb', 'rx', 'ry', 'rz',
                'rvx', 'rvy', 'rvz', 'ix', 'iy', 'iz', 'hover', 'kz', 'yaw_ctrl', 'yaw_off', 'pose_age', 'tau', 'poses',
                'refused', 'stale', 'rc0', 'rc1', 'rc2', 'rc3']
        return dict(zip(keys, f))



class LaptopDrone:

    def __init__(self, rate, hover_guess):
        sys.path.insert(0, LQR_DIR)
        from lqr import AxisLQR
        dt = 1.0 / rate
        mk = lambda: AxisLQR(dt, k=0.0096, tau=0.11, drag=0.05, u_delay=0.06, q=(400, 2500, 2500, 1), r=0.000278,
                             l_p=1.2, l_v=2.5, u_lim=120, i_lim=0.3, l_b=5.0, b_lim=1.0)
        self.ax = [mk(), mk()]
        for a in self.ax:
            a.set_scale(0.05)
        kk = G * 1.12 / max(300.0, hover_guess - 1000.0)
        self.z = AxisLQR(dt, k=kk, tau=0.05, drag=0.3, u_delay=0.03, q=(400, 2500, 100, 1), r=0.000278, l_p=0.5,
                         l_v=2.5, u_lim=max(1900 - hover_guess, hover_guess - 1150), i_lim=1.0, l_b=1.0, b_lim=6.0)
        self.z.set_scale(0.2)
        self.hover = hover_guess
        self.started = False

    def measure(self, t_now, t_cap, pose):
        for k in range(2):
            self.ax[k].measure(t_now, t_cap, pose[k])
        self.z.measure(t_now, t_cap, pose[2])

    def step(self, t, ref, ref_v, ref_a, yaw_off):
        u = [self.ax[k].step(t, ref[k], ref_v[k], ref_a[k], integrate=True) for k in range(2)]
        uz = self.z.step(t, ref[2], ref_v[2], ref_a[2], integrate=True)
        d = yaw_off
        fwd = float(np.clip(u[0] * math.cos(d) + u[1] * math.sin(d), -120, 120))
        rgt = float(np.clip(-u[0] * math.sin(d) + u[1] * math.cos(d), -120, 120))
        thr = float(np.clip(self.hover + uz, 1150, 1900))
        return fwd, rgt, thr



def run(cfg_over=None, log=False):
    c = dict(DEFAULT)
    c.update(cfg_over or {})
    rng = np.random.default_rng(c['seed'])
    n = c['n']
    if c['formation'] == 'circle':
        mis = mission.circle(n, radius=c['radius'], height=c['height'], speed=c['speed'], laps=c['laps'], amp=c['amp'],
                             freq=c['freq'])
    else:
        mis = mission.line(n, spacing=c['spacing'], height=c['height'], duration=c['line_dur'], amp=c['amp'], freq=c['freq'])
    spots = np.array([mission.evaluate(m, 0)[0][:2] for m in mis]) + rng.normal(0, 0.05, (n, 2))
    plant = Plant(rng, c, n, spots)
    method = c['method']
    T_end_mis = max(mission.t_end(m) for m in mis)
    t_move = mis[0]['m_t_move']

    T = 400.0
    nc = rng.poisson(c['stall_rate'] * c['stall_common'] / 60.0 * T)
    cst = np.sort(rng.uniform(0, T, nc))
    cdur = np.minimum(lognorm_from_med_p95(rng, c['stall_med'], c['stall_med'] * math.exp(1.645 * c['stall_sig']), nc), c['stall_max'])
    common = [(a, a + d) for a, d in zip(cst, cdur)]
    ex_up = c['slow_extra'] if c['slow_dir'] in ('up', 'both') else 0.0
    ex_dn = c['slow_extra'] if c['slow_dir'] in ('down', 'both') else 0.0
    up = [Link(rng, c, common, ex_up) for _ in range(n)]
    down = [Link(rng, c, common, ex_dn) for _ in range(n)]
    for i in range(n):
        down[i].stalls = up[i].stalls
    clocks = [proto.ClockSync() for _ in range(n)]
    next_stat = rng.uniform(0, 1.0 / c['stat_hz'], n)
    next_rc = np.zeros(n)
    fc_inbox = [deque() for _ in range(n)]
    for (t0, kind, who, val) in c['events']:
        if kind == 'stall':
            for i in (range(n) if who < 0 else [who]):
                up[i].stalls = sorted(up[i].stalls + [(t0, t0 + val)])

    fc_off = rng.integers(0, 2 ** 32, n)
    fc_ppm = rng.uniform(-60, 60, n)

    def fc_us(i, t):
        return int(fc_off[i] + t * 1e6 * (1 + fc_ppm[i] * 1e-6)) & 0xffffffff

    host_us = lambda t: int(t * 1e6 + 123456789) & 0xffffffff

    acc_bias = c['acc_bias'] * rng.uniform(-1, 1, n)
    baro_drift = rng.normal(0, 0.3, n)
    yaw_fc_off = rng.uniform(-math.pi, math.pi, n)
    tof_on = np.array(c['tof'][:n], bool)

    t_arm, t_takeoff = 1.0, 2.0
    if method == 'laptop':
        plant.p[:, 2] = c['height']
        plant.armed[:] = True
        plant.aT[:] = 0.0
        t_takeoff = -1
    t_start_cmd = 14.0
    T0 = t_start_cmd + t_move + 1.0
    t_land = T0 + T_end_mis + 2.0
    t_stop = t_land + 12.0 if method != 'laptop' else T0 + T_end_mis + c['t_end_pad']

    params = dict(c['params'])
    params.setdefault('to_h', c['height'])
    drones, lap = [], []
    if method in ('onboard', 'stream'):
        for i in range(n):
            d = ElqDrone(i, {})
            d.set_params(params)
            d.set_params(mis[i])
            drones.append(d)
    else:
        for i in range(n):
            lap.append(LaptopDrone(c['lap_rate'], plant.hover0[i] + rng.normal(0, 20)))

    cam_dt = 1.0 / c['cam_fps']
    next_cam = rng.uniform(0, cam_dt, n)
    pend = [deque() for _ in range(n)]
    latest = [None] * n
    seq = np.zeros(n, int)
    cmd = np.zeros(n, int); cmd_seq = np.zeros(n, int)
    rc_from_host = [np.array([1500, 1500, 1000, 1500.0]) for _ in range(n)]
    last_rc_rx = np.full(n, -10.0)
    out_rc = [np.array([1500, 1500, 1000, 1500.0]) for _ in range(n)]
    lap_next = 0.0
    lap_rc = [np.array([0, 0, plant.hover0[i]], float) for i in range(n)]
    lap_rc_link = [Link(rng, c, common, ex_up) for _ in range(n)] if method == 'laptop' else None
    for i, L in enumerate(lap_rc_link or []):
        L.stalls = up[i].stalls
    fc_rc = [None] * n
    fc_rc_t = np.full(n, -10.0)
    jump_left = np.zeros(n, int); jump_off = np.zeros((n, 3))
    baro_next = rng.uniform(0, 0.04, n)
    tof_next = rng.uniform(0, 0.033, n)
    laptop_fs = np.zeros(n)

    L = dict(t=[], p=[], ref=[], est=[], state=[], thr=[], sat=[], age=[])
    nsteps = int(t_stop / DT)
    ref_now = np.zeros((n, 3))
    stream_ref = [None] * n

    yaw_ev = sorted((float(e[0]), e[1], int(e[2]), float(e[3])) for e in c['events'] if e[1] in ('yaw', 'yaw_rate'))
    for s in range(nsteps):
        t = s * DT
        while yaw_ev and t >= yaw_ev[0][0]:
            _, kind, who, val = yaw_ev.pop(0)
            for i in (range(n) if who < 0 else [who]):
                if kind == 'yaw':
                    plant.yaw[i] += math.radians(val)
                else:
                    plant.yaw_rate[i] = math.radians(val)
        for i in range(n):
            if t >= next_cam[i]:
                next_cam[i] += cam_dt * (1 + 0.05 * rng.standard_normal())
                if rng.random() < c['cam_drop'] or plant.crashed[i]:
                    continue
                lat = float(lognorm_from_med_p95(rng, c['cam_lat_med'], c['cam_lat_p95']))
                noise = np.array([rng.normal(0, c['cam_sig_xy']), rng.normal(0, c['cam_sig_xy']), rng.normal(0, c['cam_sig_z'])])
                if jump_left[i] == 0 and rng.random() < c['cam_jump_rate'] * cam_dt:
                    jump_left[i] = rng.integers(1, 4); jump_off[i] = [0, 0, c['cam_jump_m'] * rng.choice([-1, 1])]
                pz = plant.p[i] + noise + (jump_off[i] if jump_left[i] else 0)
                if jump_left[i]:
                    jump_left[i] -= 1
                yaw_cam = plant.yaw[i] + math.radians(c['yaw_err_deg']) + rng.normal(0, 0.015)
                if c['cam_yaw'] == 'const':
                    yaw_cam = 0.0
                pend[i].append((t + lat, t, np.r_[pz, yaw_cam]))
        for i in range(n):
            while pend[i] and pend[i][0][0] <= t:
                t_av, t_cap, pose = pend[i].popleft()
                latest[i] = (t_cap, pose)
                if method == 'laptop':
                    lap[i].measure(t, t_cap, pose[:3])
                else:
                    want = 0
                    if t >= t_takeoff:
                        want = proto.CMD['takeoff']
                    if t >= t_start_cmd:
                        want = proto.CMD['start'] if method == 'onboard' else proto.CMD['stream']
                    if t >= t_land:
                        want = proto.CMD['land']
                    if want != cmd[i]:
                        cmd[i] = want; cmd_seq[i] = (cmd_seq[i] + 1) & 0xff
                    sp = None
                    if method == 'stream' and t >= t_start_cmd:
                        tau = t - T0
                        if tau < 0:
                            sp = None
                        else:
                            p_, v_, _ = mission.evaluate(mis[i], tau)
                            sp = (p_, v_)
                    if method == 'stream' and t >= t_start_cmd and tau < 0:
                        if stream_ref[i] is None:
                            st_ = drones[i].status()
                            stream_ref[i] = (t, np.array(st_['ref']))
                        t0s, p0s = stream_ref[i]
                        p1, v1, _ = mission.evaluate(mis[i], 0)
                        Tm = T0 - t0s
                        x = min(1.0, (t - t0s) / Tm)
                        sfac = 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5
                        sdot = (30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4) / Tm
                        sp = (p0s + (p1 - p0s) * sfac, (p1 - p0s) * sdot)
                    fr = proto.pose_frame(seq[i], pose[0], pose[1], pose[2], pose[3], host_us(t_cap), host_us(t), cmd=int(cmd[i]),
                                          cmd_seq=int(cmd_seq[i]), enable=t >= t_arm, drone_id=i + 1, t0_us=host_us(T0), sp=sp,
                                          host_off=clocks[i].offset() if c['two_way'] else None)
                    seq[i] += 1
                    up[i].send(t, ('pose', fr), c['latest_value'])
                    if t >= next_rc[i]:
                        next_rc[i] = t + 1.0 / c['rc_hz_onboard']
                        up[i].send(t, ('rc', (1500, 1500, 1000, 1500, 1500 if t >= t_arm else 1000)), c['latest_value'])
        if method != 'laptop':
            for i in range(n):
                if t >= next_stat[i]:
                    next_stat[i] += 1.0 / c['stat_hz']
                    up[i].send(t, ('stat', host_us(t)))
                for td, (kind, pl) in down[i].recv(t):
                    clocks[i].add(pl[0], host_us(td), pl[1])
        if method == 'laptop' and t >= lap_next:
            lap_next += 1.0 / c['lap_rate']
            for i in range(n):
                if t < T0 - t_move:
                    ref, rv, ra = np.r_[spots[i], c['height']], np.zeros(3), np.zeros(3)
                elif t < T0:
                    if stream_ref[i] is None:
                        stream_ref[i] = (t, np.r_[spots[i], c['height']])
                    t0s, p0s = stream_ref[i]
                    p1, _, _ = mission.evaluate(mis[i], 0)
                    Tm = T0 - t0s
                    x = min(1.0, (t - t0s) / Tm)
                    ref = p0s + (p1 - p0s) * (10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5)
                    rv = (p1 - p0s) * (30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4) / Tm
                    ra = np.zeros(3)
                else:
                    ref, rv, ra = mission.evaluate(mis[i], t - T0)
                ref_now[i] = ref
                yaw_off = latest[i][1][3] if latest[i] is not None else 0.0
                fwd, rgt, thr = lap[i].step(t, ref, rv, ra, yaw_off)
                lap_rc_link[i].send(t, ('rc', (1500 + rgt, 1500 + fwd, thr)))
        if s % FC_EVERY == 0:
            for i in range(n):
                link = lap_rc_link[i] if method == 'laptop' else up[i]
                fc_inbox[i].extend(link.recv(t))
                ncmd = c['fc_cmds_per_tick'][0 if method == 'laptop' else 1] * (2 if method == 'laptop' else 1)
                todo = [fc_inbox[i].popleft() for _ in range(min(ncmd, len(fc_inbox[i])))]
                for td, (kind, pl) in todo:
                    if kind == 'pose':
                        drones[i].msp_in(proto.MSP_ELQ_POSE, pl, fc_us(i, td))
                    elif kind == 'stat':
                        down[i].send(t, ('reply', (pl, fc_us(i, t))))
                    else:
                        last_rc_rx[i] = td
                        fc_rc[i] = pl
                rx_ok = (t - last_rc_rx[i]) < 0.2
                if method == 'laptop':
                    if fc_rc[i] is None:
                        continue
                    if t - last_rc_rx[i] > 1.0 and laptop_fs[i] == 0 and plant.p[i, 2] > 0.05:
                        laptop_fs[i] = t
                    if laptop_fs[i] > 0:
                        thr_fs = max(1000.0, fc_rc[i][2] - 150.0 * (t - laptop_fs[i]))
                        out_rc[i] = np.array([1500, 1500, thr_fs, 1500.0])
                    else:
                        out_rc[i] = np.array([fc_rc[i][0], fc_rc[i][1], fc_rc[i][2], 1500.0])
                    continue
                d = drones[i]
                armed = t >= t_arm and not plant.crashed[i] and plant.armed[i] | (t >= t_arm)
                plant.armed[i] = armed
                roll_fc = plant.tilt[i, 1] - plant.trim[i, 1] + rng.normal(0, 0.002)
                pitch_fc = plant.tilt[i, 0] - plant.trim[i, 0] + rng.normal(0, 0.002)
                yaw_fc = plant.yaw[i] - yaw_fc_off[i] + rng.normal(0, 0.003)
                az = plant.acc[i, 2] if s > 0 else 0.0
                acc_up = az + acc_bias[i] + rng.normal(0, c['acc_noise'])
                bnew = t >= baro_next[i]
                if bnew:
                    baro_next[i] += 0.04
                    baro_drift[i] += rng.normal(0, c['baro_rw'] * math.sqrt(0.04))
                    if rng.random() < c['baro_step_rate'] / 60 * 0.04:
                        baro_drift[i] += rng.choice([-1, 1]) * c['baro_step']
                baro = plant.p[i, 2] + baro_drift[i] + rng.normal(0, c['baro_noise']) + 50.0
                tnew = tof_on[i] and t >= tof_next[i] and plant.p[i, 2] < 1.6
                if tof_on[i] and t >= tof_next[i]:
                    tof_next[i] += 0.033
                tof = plant.p[i, 2] / max(0.5, math.cos(plant.tilt[i, 0]) * math.cos(plant.tilt[i, 1])) + rng.normal(0, 0.01)
                o = d.update(fc_us(i, t), roll_fc, pitch_fc, yaw_fc, acc_up, baro, bnew, tof, tnew, armed, 1, rx_ok)
                if o[5]:
                    plant.armed[i] = False
                out_rc[i] = np.array(o[1:5], float) if o[0] else np.array([1500, 1500, 1000, 1500.0])
        sticks = np.array([[r[1] - 1500, r[0] - 1500] for r in out_rc], float)
        thr = np.array([r[2] for r in out_rc], float)
        thr = np.where(plant.armed, thr, 1000.0)
        plant.step(sticks, thr)
        if s % 10 == 0:
            L['t'].append(t)
            L['p'].append(plant.p.copy())
            if method == 'laptop':
                L['ref'].append(ref_now.copy()); L['est'].append(np.full((n, 3), np.nan)); L['state'].append(np.full(n, 5))
                L['age'].append(np.zeros(n))
            else:
                dbg = [dr.debug() for dr in drones]
                L['ref'].append(np.array([[q['rx'], q['ry'], q['rz']] for q in dbg]))
                L['est'].append(np.array([[q['ex'], q['ey'], q['ez']] for q in dbg]))
                L['state'].append(np.array([q['state'] for q in dbg]))
                L['age'].append(np.array([q['pose_age'] for q in dbg]))
            L['thr'].append(thr.copy())
            L['sat'].append(plant.motor_sat.copy())
    for k in L:
        L[k] = np.array(L[k])
    res = metrics(L, mis, T0, T_end_mis, t_move, method, plant, c)
    res['cfg'] = {k: v for k, v in c.items() if k not in ('events',)}
    if log:
        res['log'] = L
    return res


def metrics(L, mis, T0, T_end, t_move, method, plant, c):
    t = L['t']
    n = len(mis)
    w = (t >= T0) & (t <= T0 + T_end)
    out = dict(method=method, drones=[])
    lags = []
    for i in range(n):
        R = np.array([mission.evaluate(mis[i], tt - T0)[0] for tt in t[w]])
        P = L['p'][w, i]
        e = P - R
        exy = np.hypot(e[:, 0], e[:, 1])
        ez = e[:, 2]
        fail = bool(plant.crashed[i]) or bool(np.any(exy > 0.4)) or bool(np.any(np.abs(ez) > 0.4)) or bool(np.any(P[:, 2] < 0.2))
        best, lag = 1e9, 0.0
        for sh in np.arange(-0.6, 0.61, 0.02):
            Rs = np.array([mission.evaluate(mis[i], tt - T0 - sh)[0] for tt in t[w][::5]])
            err = np.mean(np.sum((P[::5] - Rs) ** 2, axis=1))
            if err < best:
                best, lag = err, sh
        lags.append(lag)
        out['drones'].append(dict(rms_xy=float(np.sqrt(np.mean(exy ** 2))), max_xy=float(exy.max()), rms_z=float(np.sqrt(np.mean(ez ** 2))),
                                  max_z=float(np.abs(ez).max()), fail=fail, lag=float(lag), crashed=bool(plant.crashed[i]),
                                  motor_sat=float(np.mean(L['sat'][w, i]))))
    P = L['p'][w]
    sep = 9.0
    for i in range(n):
        for j in range(i + 1, n):
            sep = min(sep, float(np.min(np.linalg.norm(P[:, i] - P[:, j], axis=1))))
    out['min_sep'] = sep
    out['sync_spread'] = float(max(lags) - min(lags))
    out['n_fail'] = int(sum(d['fail'] for d in out['drones']))
    out['rms_xy'] = float(np.sqrt(np.mean([d['rms_xy'] ** 2 for d in out['drones']])))
    out['rms_z'] = float(np.sqrt(np.mean([d['rms_z'] ** 2 for d in out['drones']])))
    out['max_err'] = float(max(max(d['max_xy'], d['max_z']) for d in out['drones']))
    if method != 'laptop':
        st = L['state'][-1]
        out['landed'] = int(np.sum((st == 8) | (st == 0)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--method', default='onboard')
    ap.add_argument('--formation', default='circle')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--n', type=int, default=4)
    ap.add_argument('--set', action='append', default=[], help='cfg key=json value')
    ap.add_argument('--plot')
    a = ap.parse_args()
    over = dict(method=a.method, formation=a.formation, seed=a.seed, n=a.n)
    for s in a.set:
        k, v = s.split('=', 1)
        over[k] = json.loads(v)
    t0 = time.time()
    r = run(over, log=bool(a.plot))
    print(f'{a.method} {a.formation} seed {a.seed}: fails {r["n_fail"]}  rms xy {r["rms_xy"] * 100:.1f} cm  z {r["rms_z"] * 100:.1f} cm  '
          f'max {r["max_err"] * 100:.1f} cm  sync spread {r["sync_spread"]:.2f} s  min sep {r["min_sep"]:.2f} m  ({time.time() - t0:.1f} s)')
    for i, d in enumerate(r['drones']):
        print(f'  d{i + 1}: xy {d["rms_xy"] * 100:.1f}/{d["max_xy"] * 100:.1f} cm  z {d["rms_z"] * 100:.1f}/{d["max_z"] * 100:.1f} cm  lag {d["lag"]:+.2f} s'
              f'  sat {d["motor_sat"] * 100:.0f}%  {"FAIL" if d["fail"] else ""}')
    if a.plot:
        plot(r, a.plot)


def plot(r, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    L = r['log']
    n = L['p'].shape[1]
    fig, ax = plt.subplots(4, 1, figsize=(12, 12), sharex=True)
    for i in range(n):
        ax[0].plot(L['t'], L['p'][:, i, 2], label=f'd{i + 1} h')
        ax[0].plot(L['t'], L['ref'][:, i, 2], 'k:', lw=0.6)
        ax[1].plot(L['t'], L['p'][:, i, 0], label=f'd{i + 1} x')
        ax[1].plot(L['t'], L['ref'][:, i, 0], 'k:', lw=0.6)
        ax[2].plot(L['t'], L['thr'][:, i])
        ax[3].plot(L['t'], L['state'][:, i])
    ax[0].legend(); ax[0].set_ylabel('height m'); ax[1].set_ylabel('x m'); ax[2].set_ylabel('throttle'); ax[3].set_ylabel('state')
    fig.savefig(path, dpi=80)


if __name__ == '__main__':
    main()
