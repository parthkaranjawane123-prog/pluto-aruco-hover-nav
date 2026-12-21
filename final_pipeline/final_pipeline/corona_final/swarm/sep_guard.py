import math

import numpy as np

from conflict_guard import ConflictGuard, GuardConfig
import simclock

PROP = dict(margin=0.15, stop=0.30, conflict=0.55, plan=0.65, clear=0.75)
LAG_PAUSE_S, LAG_RESUME_S = 1.0, 0.5


def guard_config(floor_m, planned_m, a_max=None, xy_box=None, z_limits=None, **over):
    if not (floor_m and floor_m > 0):
        raise ValueError(f'the minimum spacing (floor) must be > 0, got {floor_m}')
    room = (planned_m - floor_m) if (planned_m and math.isfinite(planned_m)) else 0.0
    room = max(room, 0.2 * floor_m)
    d = {k: floor_m + f * room for k, f in PROP.items() if k != 'margin'}
    kw = dict(hard_min_distance=floor_m, margin=PROP['margin'] * room, stop_distance=d['stop'],
              conflict_distance=d['conflict'], clear_distance=d['clear'], plan_distance=d['plan'],
              hold_radius_m=d['clear'], step_dz_m=d['clear'], max_back_m=floor_m + room,
              back_progress_m=0.1 * room, separating_min_m=0.05 * room,
              clock_sync=True, swarm_hold=True)
    if a_max:
        kw['a_max'] = float(a_max)
    if xy_box:
        kw['xy_limits'] = tuple(float(v) for v in xy_box)
    if z_limits:
        kw['z_limits'] = tuple(float(v) for v in z_limits)
    kw.update(over)
    cfg = GuardConfig(**kw)
    cfg.validate()
    return cfg


def default_brake_mps2(share=0.5):
    import os
    import re
    h = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'control', 'firmware', 'src', 'elq_params.h')
    try:
        v = {m.group(1): float(m.group(2).rstrip('f'))
             for m in re.finditer(r'X\(\s*(\w+)\s*,\s*([-+0-9.eE]+f?)\s*,', open(h, encoding='utf-8').read())}
        return share * v['xy_k'] * v['xy_u_lim']
    except (OSError, KeyError):
        return None


def _quintic(p0, p1, v1, a1, T):
    T = max(T, 1e-3)
    A = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
    c3, c4, c5 = np.linalg.solve(A, np.array([p1 - p0, v1, a1]))
    return (p0, 0.0, 0.0, c3, c4, c5)


def _qeval(c, t):
    return (sum(c[k] * t ** k for k in range(6)), sum(k * c[k] * t ** (k - 1) for k in range(1, 6)))


class StreamedFlight:

    def __init__(self, names, missions, starts, t_move, cfg, evaluate, t_end, enabled=True, log=print):
        self.names, self.mis, self.n = list(names), list(missions), len(names)
        self.eval, self.T_end, self.Tm = evaluate, t_end(missions[0]), float(t_move)
        self.moves = []
        for i, m in enumerate(missions):
            p1, v1, a1 = evaluate(m, 0.0)
            self.moves.append([_quintic(float(starts[i][k]), float(p1[k]), float(v1[k]), float(a1[k]), self.Tm)
                               for k in range(3)])
        self.u = np.full(self.n, -self.Tm)
        self.guard = ConflictGuard(self.n, cfg) if enabled else None
        self.cfg, self.enabled, self.log = cfg, enabled, log
        self.landing = np.zeros(self.n, bool)
        self.min_d, self.min_pair, self.events, self.t_last = math.inf, None, [], None
        self.err = np.zeros(self.n)
        self.behind = np.zeros(self.n)
        self.sp_hist = [[] for _ in range(self.n)]
        self.hist_s = 5.0
        self.sp_prev = [None] * self.n
        self.evade = np.zeros((self.n, 3))
        self.offpath_m = cfg.conflict_distance - cfg.hard_min_distance
        self.off_conflict_t = {}
        self.esc_dir = {}
        self.paused = np.zeros(self.n, bool)
        self.lag_since = {}
        self.pending = {}

    def path(self, i, u):
        if u < 0:
            pv = [_qeval(self.moves[i][k], u + self.Tm) for k in range(3)]
            return np.array([q[0] for q in pv]), np.array([q[1] for q in pv])
        p, v, _ = self.eval(self.mis[i], min(u, self.T_end))
        return np.asarray(p, float), (np.asarray(v, float) if u < self.T_end else np.zeros(3))

    def path_fn(self, i, taus):
        return np.array([self.path(i, float(t) - self.Tm)[0] for t in taus])

    def finished(self):
        return not self.pending and bool(np.all((self.u >= self.T_end) | self.landing))

    def step(self, t, pos, meas_vel, flying, stale):
        dt = 0.0 if self.t_last is None else max(0.0, min(0.5, t - self.t_last))
        self.t_last = t
        pos = np.asarray(pos, float)
        for a in range(self.n):
            for b in range(a + 1, self.n):
                if flying[a] and flying[b] and np.all(np.isfinite(pos[a])) and np.all(np.isfinite(pos[b])):
                    d = float(np.linalg.norm(pos[a] - pos[b]))
                    if d < self.min_d:
                        self.min_d, self.min_pair = d, (self.names[a], self.names[b])
        k = min(1.0, dt / 0.5) if dt > 0 else 0.0
        for i in range(self.n):
            if self.sp_prev[i] is not None and np.all(np.isfinite(pos[i])):
                h = self.sp_hist[i]
                if h:
                    ds = [float(np.linalg.norm((pos[i] - q)[:2])) for _, q in h]
                    d0 = min(ds)
                    j = max(k_ for k_, d_ in enumerate(ds) if d_ <= d0 + 0.005)
                    self.err[i] += k * (ds[j] - self.err[i])
                    self.behind[i] = t - h[j][0]
        off_path = (self.err > self.offpath_m) & ~self.landing
        drifting = (self.err > 0.5 * self.offpath_m) & ~self.landing
        plan_vel = np.array([self.path(i, self.u[i])[1] for i in range(self.n)])
        land, off, off_rate = [], np.zeros((self.n, 3)), np.zeros((self.n, 3))
        rates = np.ones(self.n)
        if self.guard is not None:
            out = self.guard.step(t, pos, plan_vel, meas_vel, active=np.asarray(flying, bool), names=self.names,
                                  stale=np.asarray(stale, bool), at_start=self.u <= -self.Tm + 1e-6,
                                  tau=self.u + self.Tm, tau_speed=np.ones(self.n), path_fn=self.path_fn,
                                  finished=self.u >= self.T_end)
            rates = out.rates
            for e in out.events:
                self.events.append((t, e))
                self.log(f'SEP_GUARD {e}')
            for i in out.land:
                self._request_land(i, t, pos, 'the conflict guard found no other fix')
            if out.offset is not None:
                off, off_rate = out.offset, out.offset_rate
            land += self._off_path(t, dt, pos, meas_vel, flying, off_path, drifting)
        rates = np.array(rates, float)
        for i in range(self.n if self.guard is not None else 0):
            if self.landing[i] or not flying[i]:
                continue
            if self.behind[i] > LAG_PAUSE_S:
                self.paused[i] = True
            elif self.behind[i] < LAG_RESUME_S:
                self.paused[i] = False
            if self.paused[i]:
                rates[i] = min(rates[i], 0.0)
        for i in self.pending:
            rates[i] = 0.0
        land += self._release_landings(t, pos, flying)
        self.u = np.minimum(self.u + rates * dt, self.T_end)
        sps = []
        for i in range(self.n):
            if self.landing[i]:
                sps.append(None)
                continue
            if i in self.pending:
                q = self.pending[i][1].copy()
                self.sp_prev[i] = q
                self._remember(i, t, q)
                sps.append((q, np.zeros(3)))
                continue
            p, v = self.path(i, self.u[i])
            q = p + off[i] + self.evade[i]
            if self.cfg.xy_limits:
                x0, x1, y0, y1 = self.cfg.xy_limits
                q[0], q[1] = min(max(q[0], x0), x1), min(max(q[1], y0), y1)
            self.sp_prev[i] = q
            self._remember(i, t, q)
            sps.append((q, v * rates[i] + off_rate[i]))
        return sps, land

    def _escape(self, i, j, away, need, pos=None, flying=None):
        u = away / max(float(np.linalg.norm(away)), 1e-6)
        perp = np.array([-u[1], u[0], 0.0])
        base = (self.sp_prev[i] if self.sp_prev[i] is not None else np.zeros(3)) - self.evade[i]
        box = self.cfg.xy_limits

        def room(d):
            if not box:
                return need
            r = need
            for k, (lo, hi) in ((0, box[:2]), (1, box[2:])):
                if d[k] > 1e-9:
                    r = min(r, (hi - base[k]) / d[k])
                elif d[k] < -1e-9:
                    r = min(r, (lo - base[k]) / d[k])
            return max(0.0, r)
        def gap(d):
            if pos is None:
                return math.inf
            q = base + d * room(d)
            return min([float(np.linalg.norm((pos[k] - q)[:2])) for k in range(self.n)
                        if k not in (i, j) and (flying is None or flying[k]) and np.all(np.isfinite(pos[k]))] or [math.inf])
        best = self.esc_dir.get((i, j))
        if best is None:
            ok = lambda d: gap(d) >= self.cfg.clear_distance
            best = max((u, perp, -perp), key=lambda d: (ok(d), room(d) >= need - 1e-6, room(d) * (1.0 if d is u else 0.99)))
            self.esc_dir[(i, j)] = best
        return best * room(best)

    def _remember(self, i, t, q):
        h = self.sp_hist[i]
        if not h or t - h[-1][0] >= 0.05:
            h.append((t, np.array(q, float)))
        while h and t - h[0][0] > self.hist_s:
            h.pop(0)

    def _request_land(self, i, t, pos, why):
        if self.landing[i] or i in self.pending:
            return
        hp = (self.sp_prev[i].copy() if self.sp_prev[i] is not None
              else np.array(pos[i], float) if np.all(np.isfinite(pos[i])) else np.zeros(3))
        self.pending[i] = (t, hp)
        if self.guard is not None and hasattr(self.guard, 'landing'):
            self.guard.landing[i] = True
        self.log(f'SEP_GUARD {self.names[i]}: {why} -> LANDS (last resort): holds until the others are clear, then descends')

    def _release_landings(self, t, pos, flying):
        out = []
        for i, (t0, hp) in list(self.pending.items()):
            clear = True
            for k in range(self.n):
                if k == i or not flying[k] or self.landing[k] or not np.all(np.isfinite(pos[k])):
                    continue
                if float(np.linalg.norm((pos[k] - hp)[:2])) < self.cfg.clear_distance:
                    clear = False
            if clear or t - t0 >= self.cfg.resolve_timeout_s:
                del self.pending[i]
                self.landing[i] = True
                out.append(self.names[i])
                self.log(f'SEP_GUARD {self.names[i]}: descends now ({"neighbours clear" if clear else "waited " + format(t - t0, ".0f") + " s"})')
        return out

    def _off_path(self, t, dt, pos, meas_vel, flying, off_path, drifting):
        c, land = self.cfg, []
        want = np.zeros((self.n, 3))
        pend = np.zeros(self.n, bool)
        pend[list(self.pending)] = True
        for j in np.flatnonzero(drifting | ((self.landing | pend) & np.asarray(flying, bool))):
            if not (flying[j] and np.all(np.isfinite(pos[j]))):
                continue
            stuck = False
            for i in range(self.n):
                if i == j or not flying[i] or self.landing[i] or not np.all(np.isfinite(pos[i])):
                    continue
                dvec = pos[i] - pos[j]
                dvec[2] = 0.0
                d = float(np.linalg.norm(pos[i] - pos[j]))
                closing = float(np.dot(np.nan_to_num(meas_vel[j]) - np.nan_to_num(meas_vel[i]), pos[i] - pos[j])) > 0
                if d < c.clear_distance and (closing or (i, j) in self.esc_dir):
                    if not drifting[i] and not self.landing[i] and i not in self.pending:
                        want[i] += self._escape(i, j, dvec, c.clear_distance - d, pos, flying)
                    if d < c.conflict_distance and off_path[j] and not self.landing[j] and j not in self.pending:
                        stuck = True
                elif d >= c.clear_distance:
                    self.esc_dir.pop((i, j), None)
            if stuck:
                t0 = self.off_conflict_t.setdefault(j, t)
                if t - t0 >= c.resolve_timeout_s and not self.landing[j]:
                    self._request_land(j, t, pos, f'off its path (tracking error {self.err[j]:.2f} m) and in conflict '
                                                  f'for {t - t0:.1f} s')
            else:
                self.off_conflict_t.pop(j, None)
        step = max(0.0, dt) * math.sqrt(c.a_max * c.clear_distance)
        delta = want - self.evade
        n = np.linalg.norm(delta, axis=1, keepdims=True)
        self.evade += np.where(n > step, delta / np.maximum(n, 1e-9) * step, delta)
        return land

    def summary(self):
        md = f'{self.min_d:.3f} m ({"-".join(self.min_pair)})' if self.min_pair else 'n/a'
        return (f'SEP_GUARD summary: {"on" if self.enabled else "off"}, min distance {md} (every airborne drone), '
                f'events {len(self.events)}, landed {[self.names[i] for i in range(self.n) if self.landing[i]]}')


def add_args(ap):
    ap.add_argument('--sep-guard', choices=('on', 'off'), default='on',
                    help='in-flight inter-drone distance failsafe (conflict guard, laptop-streamed mission); off: the '
                         'drones fly the mission onboard')
    ap.add_argument('--sep-floor', type=float, default=None,
                    help='minimum spacing two drones must never go below, m (GCS: its minimum-spacing rule; default --min-sep)')
    ap.add_argument('--sep-brake', type=float, default=None,
                    help='braking acceleration, m/s^2 (GCS: from the flown parameters; default: firmware defaults x 0.5)')
    ap.add_argument('--sep-zlim', default=None, help='low,high heights a step-aside may use, m (GCS: its floor / ceiling)')
    ap.add_argument('--comm-timeout', type=float, default=1.0,
                    help='communication-loss failsafe: no status from a drone for this long -> land only that drone, s')
    ap.add_argument('--stream-hz', type=float, default=20.0, help='setpoint stream rate with the failsafe on, Hz')


def planned_closest(mission, mis, tsep=None):
    if len(mis) < 2:
        return None
    return min(mission.min_separation(mis), tsep or math.inf)


def fly_streamed(a, names, mis, planned_m, status, spin, pub_cmd, pub_sp, make_msg, stop, report=None, ctl=None,
                 log=print):
    import elq_mission as mission
    floor = a.sep_floor or a.min_sep
    zl = tuple(float(v) for v in a.sep_zlim.split(',')) if a.sep_zlim else None
    xy = (-a.cam_x_lim, a.cam_x_lim, -a.cam_y_lim, a.cam_y_lim) if (getattr(a, 'cam_x_lim', None) and getattr(a, 'cam_y_lim', None)) else None
    cfg = guard_config(floor, planned_m, a_max=a.sep_brake or default_brake_mps2(), xy_box=xy, z_limits=zl)
    starts = [tuple(status[nm]['est'][:3]) for nm in names]
    F = StreamedFlight(names, mis, starts, a.t_move + 2.0, cfg, mission.evaluate, mission.t_end, True, log)
    log(f'inter-drone distance failsafe ON (conflict guard, laptop-streamed, synchronised clocks): floor {cfg.hard_min_distance:.3f} m, '
        f'conflict < {cfg.conflict_distance:.3f} m, clear > {cfg.clear_distance:.3f} m, plan >= {cfg.plan_distance:.3f} m, '
        f'braking {cfg.a_max:.2f} m/s^2, closest planned approach {planned_m if planned_m else float("nan"):.3f} m')

    def send(sps):
        for nm, sp in zip(names, sps):
            if sp is not None:
                p, v = sp
                pub_sp[nm].publish(make_msg(' '.join(f'{x:.4f}' for x in list(p) + list(v))))

    for _ in range(5):
        send([(np.array(s, float), np.zeros(3)) for s in starts]); spin(0.05)
    for nm in names:
        pub_cmd[nm].publish(make_msg('stream'))
    dt = 1.0 / max(1.0, a.stream_hz)
    t_rep = simclock.now()
    paused = False
    comm = CommWatch(names, a.comm_timeout, log=log)
    while not stop['n'] and not F.finished():
        spin(dt)
        if ctl is not None:
            if ctl.pop('hold', False):
                paused, ctl['paused'] = True, True
                log('GCS: HOLD all (streamed mission paused, clocks stopped)')
            if ctl.pop('resume', False) and paused:
                paused, ctl['paused'] = False, False
                F.t_last = None
                log('GCS: RESUME (clocks run on)')
        now = simclock.now()
        st = [status.get(nm, {}) for nm in names]
        pos = np.array([s.get('est', [np.nan] * 3)[:3] for s in st], float)
        vel = np.array([s.get('vel', [0.0] * 3)[:3] for s in st], float)
        flying = np.array([s.get('state') in ('STREAM', 'HOLD', 'MISSION', 'LAND') for s in st])
        stale = np.array([(s.get('pose_age') or 0.0) > 0.5 for s in st])
        for nm in comm.update(now, status, {names[i] for i in range(F.n) if flying[i] and not F.landing[i]}):
            i = names.index(nm)
            F.landing[i] = True
            if F.guard is not None and hasattr(F.guard, 'landing'):
                F.guard.landing[i] = True
            for _ in range(3):
                pub_cmd[nm].publish(make_msg('land'))
        for i, nm in enumerate(names):
            if nm in comm.lost:
                ob = comm.obstacle(nm, now)
                flying[i] = ob is not None
                if ob is not None:
                    pos[i], vel[i], stale[i] = ob, 0.0, False
        if paused:
            F.t_last = now
            send([F.path(i, F.u[i]) if not F.landing[i] else None for i in range(F.n)])
            continue
        sps, land = F.step(now, pos, vel, flying, stale)
        send(sps)
        for nm in land:
            pub_cmd[nm].publish(make_msg('land'))
        for i, s in enumerate(st):
            if s.get('state') in ('LAND', 'LANDED', 'KILLED', 'OFF') and not F.landing[i]:
                F.landing[i] = True
                log(f'{names[i]} left the mission ({s.get("state")}, fault {s.get("fault")}) - the others continue')
        if report and now - t_rep >= 1.0:
            report(); t_rep = now
    for _ in range(int(2.0 / dt)):
        if stop['n']:
            break
        send([F.path(i, F.T_end) if not F.landing[i] else None for i in range(F.n)]); spin(dt)
    return F


class CommWatch:

    def __init__(self, names, comm_timeout_s=1.0, lost_obstacle_s=15.0, log=print):
        self.names, self.timeout, self.keep, self.log = list(names), float(comm_timeout_s), float(lost_obstacle_s), log
        self.last_obj, self.last_t, self.last_pos = {}, {}, {}
        self.lost = {}

    def update(self, t, status, watching):
        new = []
        for nm in self.names:
            s = status.get(nm)
            if s is not None and s is not self.last_obj.get(nm):
                self.last_obj[nm], self.last_t[nm] = s, t
                if nm not in self.lost and s.get('est'):
                    self.last_pos[nm] = list(s['est'][:3])
            if nm in watching and nm not in self.lost and t - self.last_t.get(nm, t) > self.timeout:
                self.lost[nm] = t
                new.append(nm)
                self.log(f'COMM LOSS {nm}: no status for {t - self.last_t[nm]:.1f} s (> {self.timeout:.1f} s) -> {nm} LANDS, '
                         f'the others carry on')
        return new

    def obstacle(self, nm, t):
        if nm in self.lost and t - self.lost[nm] < self.keep:
            return self.last_pos.get(nm)
        return None
