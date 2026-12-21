from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

import numpy as np

Pair = Tuple[int, int]


@dataclass
class GuardConfig:
    hard_min_distance: float = 0.15
    margin: float = 0.03
    stop_distance: float = 0.20
    conflict_distance: float = 0.30
    clear_distance: float = 0.35
    resolve_timeout_s: float = 5.0
    separating_window_s: float = 1.0
    separating_min_m: float = 0.01
    a_max: float = 0.10
    brake_fraction: float = 0.8
    lag_s: float = 0.5
    rate_slew: Optional[float] = None
    slew_a_max: Optional[float] = None
    closing_eps: float = 0.005
    back_after_s: float = 1.0
    back_speed_mps: float = 0.03
    max_back_m: float = 0.6
    reconflict_window_s: float = 30.0
    max_reconflicts: int = 3
    back_check_s: float = 3.0
    back_progress_m: float = 0.02
    lookahead_s: float = 10.0
    lookahead_dt: float = 0.25
    lookahead_hz: float = 5.0
    plan_distance: float = 0.33
    slow_factors: Tuple[float, ...] = (0.8, 0.6, 0.4, 0.2, 0.0)
    land_choice: str = 'faster'
    swarm_hold: bool = True
    clock_sync: bool = True
    sync_tol_s: float = 0.5
    sync_ramp_s: float = 1.0
    hold_radius_m: float = 0.35
    la_hold_s: float = 3.0
    max_hold_s: float = 30.0
    hold_release_s: float = 3.0
    step_aside: bool = True
    step_axis: str = 'lateral'
    step_dz_m: float = 0.35
    step_vz_mps: float = 0.10
    step_hold_s: float = 2.0
    z_limits: Tuple[float, float] = (0.25, 1.55)
    xy_limits: Tuple[float, float, float, float] = (-0.9, 0.9, -0.55, 0.55)
    max_wait_s: float = 8.0
    lookahead_land_cap: float = 3.0
    after_land_s: float = 3.0
    involvement_window_s: float = 60.0
    priority: str = 'none'

    @classmethod
    def from_dict(cls, d: Optional[dict], a_max: Optional[float] = None, v_max: Optional[float] = None) -> 'GuardConfig':
        d = dict(d or {})
        conv = {'max_reconflicts': int, 'priority': str, 'land_choice': str,
                'swarm_hold': lambda v: bool(v) if not isinstance(v, str) else v.lower() == 'true',
                'clock_sync': lambda v: bool(v) if not isinstance(v, str) else v.lower() == 'true',
                'step_aside': lambda v: bool(v) if not isinstance(v, str) else v.lower() == 'true',
                'z_limits': lambda v: tuple(float(x) for x in v), 'xy_limits': lambda v: tuple(float(x) for x in v),
                'step_axis': str, 'slow_factors': lambda v: tuple(float(x) for x in v)}
        cfg = cls(**{k: (None if v is None else conv.get(k, float)(v)) for k, v in d.items() if k in cls.__dataclass_fields__})
        if 'a_max' not in d and a_max:
            cfg.a_max = float(a_max)
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if not (0.0 < self.hard_min_distance < self.hard_min_distance + self.margin <= self.stop_distance
                < self.conflict_distance < self.clear_distance):
            raise ValueError('conflict_guard: need 0 < hard_min_distance < hard_min_distance + margin <= stop_distance'
                             f' < conflict_distance < clear_distance, got {self.hard_min_distance} + {self.margin} / '
                             f'{self.stop_distance} / {self.conflict_distance} / {self.clear_distance}')
        if (min(self.resolve_timeout_s, self.a_max, self.brake_fraction) <= 0 or self.lag_s < 0
                or (self.rate_slew is not None and self.rate_slew <= 0)):
            raise ValueError('conflict_guard: resolve_timeout_s, rate_slew, a_max, brake_fraction must be > 0')
        if min(self.lookahead_s, self.lookahead_dt, self.lookahead_hz, self.lookahead_land_cap) <= 0 \
                or self.plan_distance < self.conflict_distance or not self.slow_factors \
                or any(not 0.0 <= f < 1.0 for f in self.slow_factors):
            raise ValueError('conflict_guard: look-ahead values must be > 0, plan_distance >= conflict_distance, '
                             'slow_factors in [0, 1)')
        if self.step_axis not in ('lateral', 'vertical'):
            raise ValueError(f"conflict_guard: step_axis must be 'lateral' or 'vertical', got {self.step_axis!r}")
        if self.land_choice not in ('faster', 'troublemaker'):
            raise ValueError(f"conflict_guard: land_choice must be 'faster' or 'troublemaker', got {self.land_choice!r}")
        if self.priority not in ('index', 'none'):
            raise ValueError(f"conflict_guard: priority must be 'index' or 'none', got {self.priority!r}")
        if min(self.back_after_s, self.back_speed_mps, self.max_back_m, self.reconflict_window_s,
               self.back_check_s, self.back_progress_m) <= 0 \
                or self.max_reconflicts < 1:
            raise ValueError('conflict_guard: back_after_s, back_speed_mps, max_back_m, reconflict_window_s must be '
                             '> 0 and max_reconflicts >= 1')

    def allowed_closing_speed(self, d: float, n_closing: int) -> float:
        avail = d - self.hard_min_distance - self.margin
        if avail <= 0.0:
            return 0.0
        a = self.brake_fraction * self.a_max * max(1, n_closing)
        return float(-a * self.lag_s + np.sqrt((a * self.lag_s) ** 2 + 2.0 * a * avail))


@dataclass
class Conflict:
    start_t: float
    min_d: float
    score: np.ndarray = field(default_factory=lambda: np.zeros(2))
    duration: float = 0.0
    headon_s: float = 0.0
    speed: np.ndarray = field(default_factory=lambda: np.zeros(2))
    plan_speed: np.ndarray = field(default_factory=lambda: np.zeros(2))
    history: List[Tuple[float, float]] = field(default_factory=list)

    def separating(self, window: float, min_gain: float) -> bool:
        if len(self.history) < 3 or self.history[-1][0] - self.history[0][0] < 0.8 * window:
            return False
        tt, dd = np.array(self.history).T
        slope = np.polyfit(tt - tt[0], dd, 1)[0]
        return bool(slope * window >= min_gain)


@dataclass
class Yield:
    who: int
    other: int
    phase: str = 'back'
    backed_m: float = 0.0
    failed: bool = False
    check_t: Optional[float] = None
    check_d: float = 0.0


@dataclass
class GuardOutput:
    rates: np.ndarray
    land: List[int]
    events: List[str]
    conflicts: Dict[Pair, float]
    min_distance: float
    offset: np.ndarray = None
    offset_rate: np.ndarray = None


class ConflictGuard:

    def __init__(self, n: int, cfg: GuardConfig):
        self.n, self.cfg = n, cfg
        self.rates = np.ones(n)
        self.conflicts: Dict[Pair, Conflict] = {}
        self.landing = np.zeros(n, bool)
        self.emergency: Set[Pair] = set()
        self.stale_pairs: Set[Pair] = set()
        self.yields: Dict[Pair, Yield] = {}
        self.conflict_starts: Dict[Pair, List[float]] = {}
        self.no_yield: Set[Pair] = set()
        self.holding = False
        self.hold_since: Optional[float] = None
        self.busy: Set[int] = set()
        self.off = np.zeros((n, 3))
        self.off_tgt = np.zeros((n, 3))
        self.z_since: Dict[int, float] = {}
        self.la_caps = np.ones(n)
        self.la_order: Dict[Pair, int] = {}
        self.la_infeasible: Set[Pair] = set()
        self.la_fixable: Set[Pair] = set()
        self.la_t: Optional[float] = None
        self.la_wait_since: Dict[int, float] = {}
        self.la_when: Dict[Pair, float] = {}
        self.core: Set[int] = set()
        self.headon = np.zeros(n)
        self.t_prev: Optional[float] = None

    def _step_vectors(self, y, o, Py, Po, dir_hint):
        c = self.cfg
        if c.step_axis == 'vertical':
            return [np.array([0.0, 0.0, c.step_dz_m]), np.array([0.0, 0.0, -c.step_dz_m])]
        d = np.array([dir_hint[0], dir_hint[1]], float)
        if np.linalg.norm(d) < 1e-6:
            d = np.array([Po[0] - Py[0], Po[1] - Py[1]], float)
        if np.linalg.norm(d) < 1e-6:
            d = np.array([1.0, 0.0])
        d /= np.linalg.norm(d)
        nrm = np.array([-d[1], d[0]])
        away = np.sign(nrm @ (np.asarray(Py[:2]) - np.asarray(Po[:2]))) or 1.0
        return [np.r_[sg * m * c.step_dz_m * nrm, 0.0] for m in (1.0, 1.5) for sg in (away, -away)]

    def _in_limits(self, P):
        c = self.cfg
        return bool(np.all((P[:, 0] >= c.xy_limits[0]) & (P[:, 0] <= c.xy_limits[1]) &
                           (P[:, 1] >= c.xy_limits[2]) & (P[:, 1] <= c.xy_limits[3]) &
                           (P[:, 2] >= c.z_limits[0]) & (P[:, 2] <= c.z_limits[1])))

    def _try_step(self, key, fut, future, caps, thr, p1):
        c = self.cfg
        i, j = key
        for y in (j, i):
            if np.any(self.off_tgt[y] != 0.0) or self.landing[y]:
                continue
            o = j if y == i else i
            kk = int(np.argmin(np.linalg.norm(fut[y] - fut[o], axis=1)))
            K = len(p1[y])
            hint = p1[y][min(kk + 1, K - 1)] - p1[y][max(kk - 1, 0)]
            for vec in self._step_vectors(y, o, fut[y][kk], fut[o][kk], hint):
                cand = future(y, caps[y], vec)
                if not self._in_limits(cand):
                    continue
                if np.min(np.linalg.norm(cand - fut[o], axis=1)[1:]) < thr:
                    continue
                if all(np.min(np.linalg.norm(cand - fut[k], axis=1)[1:]) >=
                       min(c.plan_distance, float(np.linalg.norm(cand[0] - fut[k][0])) - 0.005)
                       for k in fut if k not in (y, o)):
                    return y, vec
        return None

    def _lookahead(self, t, tau, tau_speed, path_fn, live, nm, events, tau_stop=None, pred_rate=None):
        c, n = self.cfg, self.n
        tk = np.arange(0.0, c.lookahead_s + 1e-9, c.lookahead_dt)
        grid = [tau[i] + tau_speed[i] * tk for i in range(n)]
        p1 = [np.asarray(path_fn(i, grid[i]), float).reshape(-1, 3) for i in range(n)]

        stop = np.full(n, np.inf) if tau_stop is None else tau_stop
        base = np.ones(n) if pred_rate is None else pred_rate

        def future(i, f, vec=None):
            f = min(f, base[i])
            if f >= 1.0 and not np.isfinite(stop[i]):
                return lift(i, p1[i], vec)
            q = np.minimum(tau[i] + tau_speed[i] * f * tk, max(stop[i], tau[i]))
            return lift(i, np.stack([np.interp(q, grid[i], p1[i][:, k]) for k in range(3)], 1), vec)

        caps = np.ones(n)
        lift = lambda i, P, vec=None: P + (self.off_tgt[i] if vec is None else np.asarray(vec, float))
        fut = {i: future(i, 1.0) for i in range(n)}
        held = {w for w in range(n) if self.holding and w not in self.busy and live[w]}
        for w in held:
            fut[w] = future(w, 0.0)
        fixable, infeasible, handled = set(), set(), set()
        when: Dict[Pair, float] = {}
        pairs = [(i, j) for i in range(n) for j in range(i + 1, n) if live[i] and live[j]
                 and not (i in held and j in held)]
        for _ in range(len(pairs)):
            worst = None
            for key in pairs:
                if key in handled:
                    continue
                d = np.linalg.norm(fut[key[0]] - fut[key[1]], axis=1)
                thr = min(c.plan_distance, d[0] - 0.005)
                bad = d[1:] < thr
                k = int(np.argmax(bad)) + 1 if np.any(bad) else None
                if k is not None and (worst is None or k < worst[1]):
                    worst = (key, k)
            if worst is None:
                break
            key, _k = worst
            handled.add(key)
            when[key] = float(tk[_k])
            i, j = key
            pref = self.la_order.get(key)
            thr = min(c.plan_distance, float(np.linalg.norm(fut[i][0] - fut[j][0])) - 0.005)
            best = None
            for y in ([pref] if pref is not None else []) + [w for w in (j, i) if w != pref]:
                if y in held:
                    continue
                o = j if y == i else i
                for f in c.slow_factors:
                    cand = min(caps[y], f)
                    if np.min(np.linalg.norm(future(y, cand) - fut[o], axis=1)[1:]) >= thr:
                        if best is None or cand > best[1] + 1e-9:
                            best = (y, cand)
                        break
                if best is not None and y == pref:
                    break
            if best is None:
                step = self._try_step(key, fut, future, caps, thr, p1) if c.step_aside else None
                if step is not None:
                    y, vec = step
                    self.off_tgt[y] = vec
                    self.z_since[y] = t
                    fut[y] = future(y, caps[y])
                    fixable.add(key)
                    o = j if y == i else i
                    events.append(f'{nm[i]}-{nm[j]}: LOOK-AHEAD: no speed-only fix -> {nm[y]} STEPS ASIDE '
                                  f'{np.linalg.norm(vec):.2f} m ({vec[0]:+.2f}, {vec[1]:+.2f}, {vec[2]:+.2f}) to let '
                                  f'{nm[o]} pass, then returns to its trajectory')
                    continue
                infeasible.add(key)
                continue
            y, cand = best
            caps[y] = cand
            fut[y] = future(y, cand)
            fixable.add(key)
            if self.la_order.get(key) != y:
                self.la_order[key] = y
                o = j if y == i else i
                events.append(f'{nm[i]}-{nm[j]}: LOOK-AHEAD predicts a conflict -> {nm[y]} '
                              f'{"waits" if cand == 0 else "slows to %.0f %%" % (100 * cand)} to let {nm[o]} pass first')
        waits = {}
        for key, y in self.la_order.items():
            if key in fixable and caps[y] < 0.05:
                waits.setdefault(y, set()).add(key[0] if y == key[1] else key[1])
        released = set()
        for start in list(waits):
            path, node = [start], start
            while node in waits and len(path) <= n:
                node = min(waits[node])
                if node in path:
                    cyc = path[path.index(node):]
                    released.add(min(cyc))
                    break
                path.append(node)
        for w in range(n):
            if caps[w] < 0.05:
                self.la_wait_since.setdefault(w, t)
                if t - self.la_wait_since[w] > c.max_wait_s:
                    released.add(w)
            else:
                self.la_wait_since.pop(w, None)
        for w in released:
            caps[w] = 1.0
            self.la_wait_since.pop(w, None)
            for key in [k for k, y in self.la_order.items() if y == w]:
                fixable.discard(key)
            events.append(f'{nm[w]}: LOOK-AHEAD deadlock breaker -> {nm[w]} goes (waiting cycle or > {c.max_wait_s:.0f} s)')
        for key in list(self.la_order):
            if key not in fixable:
                del self.la_order[key]
        for w in range(n):
            if np.any(self.off_tgt[w] != 0.0) and t - self.z_since.get(w, t) >= c.step_hold_s:
                back = future(w, caps[w], np.zeros(3))
                if all(np.min(np.linalg.norm(back - fut[o], axis=1)) >= c.plan_distance
                       for o in range(n) if o != w and live[o]):
                    self.off_tgt[w] = np.zeros(3)
                    fut[w] = back
                    events.append(f'{nm[w]}: path clear -> RETURNS to its trajectory')
        for key in infeasible - self.la_infeasible:
            events.append(f'{nm[key[0]]}-{nm[key[1]]}: LOOK-AHEAD finds no speed-only fix (e.g. head-on on the same '
                          f'path): left to slow-down / backing / landing')
        self.la_caps, self.la_fixable, self.la_infeasible = caps, fixable, infeasible
        self.la_when = when

    def step(self, t: float, pos: np.ndarray, plan_vel: np.ndarray, meas_vel: Optional[np.ndarray] = None,
             active: Optional[np.ndarray] = None, names: Optional[List[str]] = None,
             stale: Optional[np.ndarray] = None, at_start: Optional[np.ndarray] = None,
             tau: Optional[np.ndarray] = None, tau_speed: Optional[np.ndarray] = None,
             path_fn=None, finished: Optional[np.ndarray] = None,
             hold_for: Optional[Set[int]] = None, rate_cap: Optional[np.ndarray] = None,
             tau_stop: Optional[np.ndarray] = None, pred_rate: Optional[np.ndarray] = None) -> GuardOutput:
        c, n = self.cfg, self.n
        pos = np.asarray(pos, float).reshape(n, 3)
        plan_vel = np.asarray(plan_vel, float).reshape(n, 3)
        meas_vel = np.zeros((n, 3)) if meas_vel is None else np.nan_to_num(np.asarray(meas_vel, float).reshape(n, 3))
        active = np.ones(n, bool) if active is None else np.asarray(active, bool)
        stale = np.zeros(n, bool) if stale is None else np.asarray(stale, bool)
        at_start = np.zeros(n, bool) if at_start is None else np.asarray(at_start, bool)
        backing = self.rates < -1e-6
        eff_vel = np.where(backing[:, None], -plan_vel, plan_vel)
        speed = np.linalg.norm(plan_vel, axis=1)
        pair_d: Dict[Pair, float] = {}
        pair_close: Dict[Pair, np.ndarray] = {}
        back_blocked = np.zeros(n, bool)
        stale_now: Set[Pair] = set()
        headon_now = np.zeros(n, bool)
        nm = names or [str(k) for k in range(n)]
        dt = 0.0 if self.t_prev is None else max(0.0, t - self.t_prev)
        self.t_prev = t
        events: List[str] = []
        land: List[int] = []
        target = np.ones(n)
        if path_fn is not None and tau is not None:
            if self.la_t is None or t - self.la_t >= 1.0 / c.lookahead_hz:
                self.la_t = t
                self._lookahead(t, np.asarray(tau, float),
                                np.ones(n) if tau_speed is None else np.asarray(tau_speed, float),
                                path_fn, active & ~self.landing, nm, events,
                                np.full(n, np.inf) if tau_stop is None else np.asarray(tau_stop, float),
                                np.ones(n) if pred_rate is None else np.clip(np.asarray(pred_rate, float), 0.0, 1.0))
            target = np.minimum(target, self.la_caps)
        if rate_cap is not None:
            target = np.minimum(target, np.clip(np.asarray(rate_cap, float).reshape(n), -1.0, 1.0))
        stop_now = np.zeros(n, bool)
        dmin = float('inf')

        for i in range(n):
            for j in range(i + 1, n):
                key = (i, j)
                ok = active[i] and active[j] and np.all(np.isfinite(pos[i])) and np.all(np.isfinite(pos[j]))
                if not ok:
                    if key in self.conflicts:
                        del self.conflicts[key]
                        events.append(f'{nm[i]}-{nm[j]}: conflict dropped (a drone stopped flying or lost its pose)')
                    self.emergency.discard(key)
                    self.yields.pop(key, None)
                    continue
                rel = pos[j] - pos[i]
                d = float(np.linalg.norm(rel))
                dmin = min(dmin, d)
                u = rel / d if d > 1e-9 else np.zeros(3)
                plan_close = np.array([eff_vel[i] @ u, -(eff_vel[j] @ u)])
                pair_d[key], pair_close[key] = d, plan_close
                fwd_close = np.array([plan_vel[i] @ u, -(plan_vel[j] @ u)])
                for k, who in enumerate((i, j)):
                    if backing[who] and plan_close[k] > c.closing_eps and d < c.conflict_distance:
                        back_blocked[who] = True
                meas_close = np.array([meas_vel[i] @ u, -(meas_vel[j] @ u)])
                closers = [who for k, who in enumerate((i, j)) if plan_close[k] > c.closing_eps]

                if closers:
                    vc = float(np.sum(np.maximum(plan_close, 0.0)))
                    r = min(1.0, c.allowed_closing_speed(d, len(closers)) / vc)
                    for who in closers:
                        target[who] = min(target[who], r)
                if d < c.hard_min_distance + c.margin and (closers or np.any(meas_close > c.closing_eps)):
                    for who in (closers or [i, j]):
                        stop_now[who] = True
                    if key not in self.emergency:
                        self.emergency.add(key)
                        events.append(f'{nm[i]}-{nm[j]}: EMERGENCY STOP at {d:.3f} m (< {c.hard_min_distance + c.margin:.2f} m '
                                      f'and still closing)')
                elif d >= c.hard_min_distance + c.margin + 0.02:
                    self.emergency.discard(key)

                if stale[i] or stale[j]:
                    stale_now.add(key)
                    if d < c.clear_distance:
                        target[i] = target[j] = 0.0
                        if key not in self.stale_pairs:
                            self.stale_pairs.add(key)
                            events.append(f'{nm[i]}-{nm[j]}: pose of {nm[i] if stale[i] else nm[j]} stale/implausible '
                                          f'at {d:.3f} m (last good): both hold, conflict timer paused')
                    if key in self.conflicts:
                        self.conflicts[key].start_t += dt
                    continue
                self.stale_pairs.discard(key)

                conf = self.conflicts.get(key)
                if conf is None:
                    if d >= c.conflict_distance:
                        continue
                    conf = self.conflicts[key] = Conflict(start_t=t, min_d=d)
                    events.append(f'{nm[i]}-{nm[j]}: CONFLICT at {d:.3f} m (< {c.conflict_distance:.2f} m), slowing '
                                  f'whoever closes in')
                    starts = [s0 for s0 in self.conflict_starts.get(key, []) if s0 > t - c.reconflict_window_s] + [t]
                    self.conflict_starts[key] = starts
                    if len(starts) >= c.max_reconflicts and key not in self.no_yield:
                        self.no_yield.add(key)
                        events.append(f'{nm[i]}-{nm[j]}: {len(starts)} conflicts within {c.reconflict_window_s:.0f} s '
                                      f'-> no more backing up for this pair (timeout lands one)')
                elif d > c.clear_distance:
                    del self.conflicts[key]
                    events.append(f'{nm[i]}-{nm[j]}: resolved at {d:.3f} m after {t - conf.start_t:.1f} s '
                                  f'(closest {conf.min_d:.3f} m)')
                    continue
                conf.min_d = min(conf.min_d, d)
                conf.history.append((t, d))
                while conf.history and conf.history[0][0] < t - c.separating_window_s:
                    conf.history.pop(0)
                conf.score += (np.maximum(fwd_close, 0.0) + np.maximum(meas_close, 0.0)) * dt
                conf.duration += dt
                conf.speed += np.array([np.linalg.norm(meas_vel[i]), np.linalg.norm(meas_vel[j])]) * dt
                conf.plan_speed += np.array([speed[i] * max(self.rates[i], 0.0), speed[j] * max(self.rates[j], 0.0)]) * dt
                if np.all(fwd_close > c.closing_eps):
                    headon_now[i] = headon_now[j] = True
                    conf.headon_s += dt
                slow = float(np.clip((d - c.stop_distance) / (c.clear_distance - c.stop_distance), 0.0, 1.0))
                yielders = closers
                if c.priority == 'index' and len(closers) == 2:
                    yielders = [j]
                for who in yielders:
                    target[who] = min(target[who], slow)

                sep = conf.separating(c.separating_window_s, c.separating_min_m)
                y = self.yields.get(key)
                if (y is None and key not in self.no_yield and conf.duration >= c.back_after_s and not sep
                        and not (self.landing[i] or self.landing[j])):
                    s = conf.score / max(conf.duration, 1e-9)
                    if c.priority == 'index':
                        order = [j, i]
                    else:
                        order = [j, i] if s[1] >= s[0] else [i, j]
                    who = next((w for w in order if not at_start[w]), None)
                    if who is not None:
                        y = self.yields[key] = Yield(who=who, other=j if who == i else i)
                        events.append(f'{nm[i]}-{nm[j]}: stalled at {d:.3f} m -> {nm[who]} BACKS UP along its path '
                                      f'(up to {c.max_back_m:.2f} m) to let {nm[y.other]} pass')
                if y is not None and not y.failed:
                    conf.start_t += dt

                age = t - conf.start_t
                clearing = d >= c.conflict_distance and not (conf.history and d < conf.history[0][1])
                solving = (sep or clearing) and age < 2 * c.resolve_timeout_s
                if key in self.la_fixable and age < c.lookahead_land_cap * c.resolve_timeout_s:
                    solving = True
                if (age >= c.resolve_timeout_s and not solving and not (self.landing[i] or self.landing[j])
                        and c.step_aside and self.la_t is not None):
                    stepper = None
                    for y in (j, i):
                        if np.any(self.off_tgt[y] != 0.0):
                            continue
                        o = j if y == i else i
                        for vec in self._step_vectors(y, o, pos[y], pos[o], plan_vel[y]):
                            tgt = (pos[y] + vec)[None]
                            clear = all(np.linalg.norm(pos[k] - tgt[0]) >= c.plan_distance
                                        for k in range(n) if k != y and active[k] and np.all(np.isfinite(pos[k])))
                            if self._in_limits(tgt) and clear:
                                stepper = (y, vec)
                                break
                        if stepper:
                            break
                    if stepper:
                        y, vec = stepper
                        self.off_tgt[y], self.z_since[y] = vec, t
                        conf.start_t = t
                        events.append(f'{nm[i]}-{nm[j]}: NOT resolved after {c.resolve_timeout_s:.1f} s -> {nm[y]} '
                                      f'STEPS ASIDE {np.linalg.norm(vec):.2f} m instead of landing')
                        continue
                if age >= c.resolve_timeout_s and not solving and not (self.landing[i] or self.landing[j]):
                    s = conf.score / max(conf.duration, 1e-9)
                    ni, nj = self.headon[i], self.headon[j]
                    vs = conf.speed / max(conf.duration, 1e-9)
                    vp = conf.plan_speed / max(conf.duration, 1e-9)
                    if c.land_choice == 'faster':
                        if abs(vs[0] - vs[1]) > 0.005:
                            who = i if vs[0] > vs[1] else j
                        elif abs(vp[0] - vp[1]) > 0.005:
                            who = i if vp[0] > vp[1] else j
                        else:
                            who = j if s[1] >= s[0] else i
                    elif conf.headon_s > 0.2 and abs(ni - nj) > 0.5:
                        who = i if ni > nj else j
                    else:
                        who = j if s[1] >= s[0] else i
                    self.landing[who] = True
                    land.append(who)
                    for other_key, oc in self.conflicts.items():
                        if other_key != key:
                            oc.start_t = max(oc.start_t, t - c.resolve_timeout_s + c.after_land_s)
                    events.append(f'{nm[i]}-{nm[j]}: NOT resolved after {c.resolve_timeout_s:.1f} s ({d:.3f} m, '
                                  f'closest {conf.min_d:.3f} m) -> {nm[who]} LANDS (mean speed {nm[i]} {vs[0]*100:.1f}, '
                                  f'{nm[j]} {vs[1]*100:.1f} cm/s; head-on time '
                                  f'{nm[i]} {ni:.1f} s, {nm[j]} {nj:.1f} s; closing-in score '
                                  f'{nm[i]} {s[0]:.3f}, {nm[j]} {s[1]:.3f} m/s)')

        for key in list(self.yields):
            y = self.yields[key]
            d = pair_d.get(key)
            if d is None or self.landing[y.who]:
                del self.yields[key]
                continue
            other_close = pair_close[key][0 if y.other == key[0] else 1]
            a, b = nm[key[0]], nm[key[1]]
            if key in stale_now:
                target[y.who] = min(target[y.who], 0.0)
                y.check_t = None
                continue
            if y.phase == 'wait' and not y.failed and d < c.conflict_distance:
                y.phase, y.check_t = 'back', None
            if y.phase == 'back':
                if y.check_t is None:
                    y.check_t, y.check_d = t, d
                no_progress = (t - y.check_t >= c.back_check_s and d - y.check_d < c.back_progress_m
                               and self.rates[y.other] * speed[y.other] < c.closing_eps)
                if t - y.check_t >= c.back_check_s and not no_progress:
                    y.check_t, y.check_d = t, d
                if d > c.clear_distance:
                    y.phase = 'wait'
                elif y.backed_m >= c.max_back_m or at_start[y.who] or back_blocked[y.who] or no_progress:
                    why = ('backed up %.2f m' % y.backed_m if y.backed_m >= c.max_back_m else
                           'at the start of its path' if at_start[y.who] else
                           'another drone behind it' if back_blocked[y.who] else
                           'backing does not open the gap')
                    y.failed, y.phase = True, 'wait'
                    events.append(f'{a}-{b}: backing up FAILED for {nm[y.who]} ({why}) at {d:.3f} m: conflict timer '
                                  f'runs again')
                else:
                    target[y.who] = -min(1.0, c.back_speed_mps / max(speed[y.who], 1e-3))
            if y.phase == 'wait':
                target[y.who] = min(target[y.who], 0.0)
                if d > c.clear_distance and other_close <= c.closing_eps:
                    del self.yields[key]
                    if not y.failed:
                        events.append(f'{a}-{b}: {nm[y.other]} has passed ({d:.3f} m), {nm[y.who]} resumes after '
                                      f'backing up {y.backed_m:.2f} m')

        self.headon = self.headon * np.exp(-dt / c.involvement_window_s) + headon_now * dt
        busy = set()
        for (a, b) in self.conflicts:
            busy.update((a, b))
        for key, y in self.yields.items():
            busy.update((y.who, y.other))
        for key in self.la_order:
            if self.la_when.get(key, 0.0) <= c.la_hold_s:
                busy.update(key)
        for w in range(n):
            if np.any(self.off_tgt[w] != 0.0) or np.linalg.norm(self.off[w]) > 0.01:
                busy.add(w)
                busy.update(o for key, yy in self.la_order.items() if w in key for o in key)
        busy = {w for w in busy if active[w] and not self.landing[w]}
        core = set(busy)
        for w in range(n):
            if w in busy or not active[w] or self.landing[w] or not np.all(np.isfinite(pos[w])):
                continue
            if any(np.all(np.isfinite(pos[b])) and np.linalg.norm(pos[w] - pos[b]) < c.hold_radius_m for b in core):
                busy.add(w)
        busy.update(w for w in (hold_for or ()) if active[w] and not self.landing[w])
        if busy and (self.hold_since is None or not core <= self.core):
            self.hold_since = t
        self.core = core if busy else set()
        self.busy = set(busy)
        if not busy:
            self.hold_since = None
        overdue = self.hold_since is not None and t - self.hold_since > c.max_hold_s
        if overdue and t - self.hold_since > c.max_hold_s + c.hold_release_s:
            self.hold_since = t
            overdue = False
        if c.swarm_hold and busy and not overdue:
            for w in range(n):
                if w not in busy and active[w] and not self.landing[w]:
                    target[w] = min(target[w], 0.0)
            if not self.holding:
                events.append(f'SWARM HOLD: {", ".join(nm[w] for w in sorted(busy))} solve a conflict, '
                              f'{", ".join(nm[w] for w in range(n) if w not in busy and active[w]) or "nobody else"} hold')
            self.holding = True
        if c.clock_sync and tau is not None:
            ts = np.ones(n) if tau_speed is None else np.maximum(np.asarray(tau_speed, float), 1e-9)
            clk = np.asarray(tau, float) / ts
            fin = np.zeros(n, bool) if finished is None else np.asarray(finished, bool)
            live = [w for w in range(n) if active[w] and not self.landing[w] and not fin[w]]
            if len(live) > 1:
                coord = set(busy)
                for key in self.la_order:
                    coord.update(key)
                for y in self.yields.values():
                    coord.update((y.who, y.other))
                coord.update(w for w in range(n) if self.la_caps[w] < 1.0)
                slowest = min(clk[w] for w in live)
                for w in live:
                    if w in coord:
                        continue
                    lead = clk[w] - slowest - c.sync_tol_s
                    if lead > 0.0:
                        target[w] = min(target[w], float(np.clip(1.0 - lead / c.sync_ramp_s, 0.0, 1.0)))
        if self.holding and not (c.swarm_hold and busy and not overdue):
            self.holding = False
            events.append('SWARM RESUMES: ' + ('hold longer than %.0f s, every drone continues' % c.max_hold_s
                                               if overdue else 'conflict solved, every drone continues its trajectory'))
        a_slew = c.a_max if c.slew_a_max is None else c.slew_a_max
        slew = np.full(n, c.rate_slew) if c.rate_slew is not None else a_slew / np.maximum(speed, 1e-3)
        step_max = slew * dt
        if dt > 0:
            self.rates = np.clip(target, self.rates - step_max, self.rates + step_max)
        self.rates = np.clip(self.rates, -1.0, 1.0)
        self.rates[stop_now | self.landing] = 0.0
        self.rates[at_start & (self.rates < 0)] = 0.0
        for y in self.yields.values():
            y.backed_m += max(0.0, -self.rates[y.who]) * speed[y.who] * dt
        off_prev = self.off.copy()
        if dt > 0:
            for y in range(n):
                delta = self.off_tgt[y] - self.off[y]
                dist = float(np.linalg.norm(delta))
                if dist < 1e-9:
                    continue
                stp = delta * min(1.0, c.step_vz_mps * dt / dist)
                for k in range(n):
                    if k == y or not active[k] or not np.all(np.isfinite(pos[k])) or not np.all(np.isfinite(pos[y])):
                        continue
                    rel = pos[k] - pos[y]
                    if float(np.linalg.norm(rel)) < c.conflict_distance and float(rel @ stp) > 0.0:
                        stp = np.zeros(3)
                        break
                self.off[y] = self.off[y] + stp
        off_rate = (self.off - off_prev) / dt if dt > 0 else np.zeros((n, 3))
        active_d = {k: float(np.linalg.norm(pos[k[1]] - pos[k[0]])) for k in self.conflicts}
        return GuardOutput(rates=self.rates.copy(), land=land, events=events, conflicts=active_d, min_distance=dmin,
                           offset=self.off.copy(), offset_rate=off_rate)
