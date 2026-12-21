import math

import numpy as np

from oscillation_trajectory import Formation

DEFAULTS = dict(enabled=True, amplitude=0.2, frequency=0.05, rate_hz=40.0, phase_step_deg='auto',
                order_axis=0, leftmost_is_min=True, start_delay_s=2.0, ramp_s=8.0, duration_s=60.0,
                max_tracking_error=0.25, orbit=False, orbit_period_s=20.0, orbit_direction=1)
ROUND_DECIMALS = 6


def load_settings(cfg):
    raw = cfg.get('oscillation') or {}
    unknown = set(raw) - set(DEFAULTS)
    if unknown:
        raise ValueError(f'oscillation: unknown keys {sorted(unknown)}')
    s = {**DEFAULTS, **raw}
    if not s['enabled']:
        return None
    step = s['phase_step_deg']
    s['phase_step_deg'] = 'auto' if str(step).strip().lower() == 'auto' else float(step)
    for k in ('amplitude', 'frequency', 'rate_hz', 'start_delay_s', 'ramp_s', 'duration_s',
              'max_tracking_error', 'orbit_period_s'):
        s[k] = float(s[k])
    s['order_axis'], s['orbit_direction'] = int(s['order_axis']), int(s['orbit_direction'])
    s['leftmost_is_min'], s['orbit'] = bool(s['leftmost_is_min']), bool(s['orbit'])
    for k in ('start_delay_s', 'ramp_s', 'duration_s'):
        if s[k] < 0:
            raise ValueError(f'oscillation.{k} must be >= 0')
    for k in ('amplitude', 'frequency', 'rate_hz', 'max_tracking_error', 'orbit_period_s'):
        if not s[k] > 0:
            raise ValueError(f'oscillation.{k} must be > 0')
    if s['order_axis'] not in (0, 1):
        raise ValueError('oscillation.order_axis must be 0 (x) or 1 (y)')
    if s['orbit_direction'] not in (1, -1):
        raise ValueError('oscillation.orbit_direction must be 1 or -1')
    if s['duration_s'] > 0 and s['duration_s'] < 2 * s['ramp_s']:
        raise ValueError('oscillation.duration_s must be >= 2 * ramp_s (fade in + fade out)')
    peak = s['amplitude'] * 2.0 * math.pi * s['frequency']
    lim = float(cfg['controller']['setpoint_speed_z'])
    if peak >= lim:
        raise ValueError(
            f'oscillation: peak vertical speed amplitude*2*pi*frequency = {peak:.3f} m/s must stay below '
            f'controller.setpoint_speed_z = {lim} m/s, otherwise the controller clips the wave. E.g. '
            f'frequency <= {0.9 * lim / (2 * math.pi * s["amplitude"]):.4f} Hz for amplitude {s["amplitude"]} m, '
            f'or amplitude <= {0.9 * lim / (2 * math.pi * s["frequency"]):.3f} m for frequency {s["frequency"]} Hz')
    return s


def _fade(u):
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return 0.5 - 0.5 * math.cos(math.pi * u)


def envelope(s, t):
    r, T = s['ramp_s'], s['duration_s']
    e = _fade(t / r) if r > 0 else 1.0
    if T > 0:
        e = min(e, _fade((T - t) / r) if r > 0 else (1.0 if t < T else 0.0))
    return e


def faded_time(s, t):
    r, T = s['ramp_s'], s['duration_s']
    if T > 0:
        t = min(max(t, 0.0), T)
    t = max(t, 0.0)
    if r <= 0:
        return t
    g = lambda u: 0.5 * u - r / (2.0 * math.pi) * math.sin(math.pi * u / r)
    if t <= r:
        return g(t)
    if T > 0 and t > T - r:
        return (T - r) - g(T - t)
    return r / 2.0 + (t - r)


class Oscillation:

    def __init__(self, s, means, orbit=False, max_speed_xy=None):
        self.s = s
        self.means = np.round(np.asarray(means, float).reshape(-1, 3), ROUND_DECIMALS)
        self.n = len(self.means)
        if len({tuple(m) for m in self.means.tolist()}) != self.n:
            raise ValueError('two drones have the same mean position')
        self.step = 360.0 / self.n if s['phase_step_deg'] == 'auto' else s['phase_step_deg']
        self.formation = Formation(self.means.tolist(), amplitude=s['amplitude'], frequency=s['frequency'],
                                   rate_hz=s['rate_hz'], phase_step_deg=self.step, order_axis=s['order_axis'],
                                   leftmost_is_min=s['leftmost_is_min'])
        self.gens = self.formation.generators_for_assignment({i: self.means[i].tolist() for i in range(self.n)})
        self.phases = np.array([self.formation.phase_deg(self.means[i].tolist()) for i in range(self.n)])
        for i in range(self.n):
            tr = self.gens[i].traj
            if not np.allclose([tr.x_mean, tr.y_mean, tr.z_mean], self.means[i], atol=0.0, rtol=0.0):
                raise RuntimeError(f'generator {i} is not on mean position {i}')
            if not math.isclose(tr.phase, math.radians(self.phases[i]), abs_tol=1e-12):
                raise RuntimeError(f'generator {i} phase mismatch')
        self.orbit = bool(orbit)
        self.centre = self.means[:, :2].mean(axis=0)
        d = self.means[:, :2] - self.centre
        self.radius = np.hypot(d[:, 0], d[:, 1])
        self.angle0 = np.arctan2(d[:, 1], d[:, 0])
        self.period = s['orbit_period_s']
        if self.orbit and max_speed_xy and self.radius.size and self.radius.max() > 0:
            self.period = max(self.period, 2.0 * math.pi * float(self.radius.max()) / max_speed_xy)
        self.omega = s['orbit_direction'] * 2.0 * math.pi / self.period

    def setpoints(self, t):
        out = np.empty((self.n, 3))
        for i in range(self.n):
            tk, x, y, z, _vz, _az = self.gens[i].at_time(t)
            zm = self.means[i, 2]
            if self.orbit:
                a = self.angle0[i] + self.omega * tk
                x, y = self.centre[0] + self.radius[i] * math.cos(a), self.centre[1] + self.radius[i] * math.sin(a)
                z = zm + self.s['amplitude'] * math.sin(
                    2 * math.pi * self.s['frequency'] * (tk + self.angle0[i] / self.omega))
            out[i] = (x, y, z if self.orbit else zm + envelope(self.s, tk) * (z - zm))
        return out

    def final_setpoints(self):
        p = self.setpoints(self.s['duration_s'])
        p[:, 2] = self.means[:, 2]
        return p

    def check(self, cfg, ground_depths, camera, names, check_visible):
        s, dt = self.s, 1.0 / self.s['rate_hz']
        horizon = s['duration_s'] if s['duration_s'] > 0 else \
            s['ramp_s'] + max(2.0 / s['frequency'], s['orbit_period_s'] if self.orbit else 0.0)
        ts = np.arange(0.0, horizon + dt, dt)
        P = np.array([self.setpoints(t) for t in ts])
        self.reset()
        speed = float(np.max(np.abs(np.diff(P[:, :, 2], axis=0)))) / dt if len(ts) > 1 else 0.0
        lim = float(cfg['controller']['setpoint_speed_z'])
        if speed >= lim:
            raise ValueError(f'oscillation commands {speed:.3f} m/s vertically (fade-in included), '
                             f'controller.setpoint_speed_z is {lim} m/s: raise ramp_s or lower amplitude/frequency')
        if self.orbit and len(ts) > 1:
            vxy = float(np.max(np.linalg.norm(np.diff(P[:, :, :2], axis=0), axis=2))) / dt
            lim_xy = float(cfg['controller']['setpoint_speed_xy'])
            if vxy >= lim_xy:
                raise ValueError(f'orbit commands {vxy:.3f} m/s horizontally, controller.setpoint_speed_xy is '
                                 f'{lim_xy} m/s: raise orbit_period_s')
            self.speed_xy = vxy
        for i, name in enumerate(names):
            check_visible(P[::10, i, :], ground_depths[i], camera, cfg, f'{name} oscillation')
        return speed

    def reset(self):
        for g in self.gens.values():
            g.reset()

    def describe(self, names):
        s = self.s
        axis = 'xy'[s['order_axis']]
        lines = [f"oscillation: z = mean + {s['amplitude']} m * sin(2pi*{s['frequency']} Hz*t + phase), "
                 f"{s['rate_hz']:.0f} Hz, phase from {axis} order ({'smallest' if s['leftmost_is_min'] else 'largest'}"
                 f" {axis} = leftmost = 0 deg, step {self.step:g} deg{' (auto = 360/N)' if s['phase_step_deg'] == 'auto' else ''})"]
        if self.orbit:
            lines.append(f"  + orbit: ring turns about [{self.centre[0]:+.3f} {self.centre[1]:+.3f}], one turn per "
                         f"{self.period:.1f} s{'' if self.period == s['orbit_period_s'] else ' (orbit_period_s raised for this radius)'} ({'+x towards +y' if s['orbit_direction'] > 0 else '+y towards +x'}),"
                         f" radius {self.radius.mean():.3f} m, peak {getattr(self, 'speed_xy', 0.0):.3f} m/s")
        for i in sorted(range(self.n), key=lambda i: self.phases[i]):
            m = self.means[i]
            lines.append(f'    {names[i]:<9} mean [{m[0]:+.3f} {m[1]:+.3f} {m[2]:.3f}]  phase {self.phases[i]:6.1f} deg')
        return '\n'.join(lines)
