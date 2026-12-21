import copy
import math

MIN_SEPARATION_M = 0.15
HEIGHT_RANGE_M = (0.25, 1.50)


def apply(cfg, mission, n_drones):
    m = dict(mission or {})
    kind = str(m.get('kind', 'circle'))
    if kind not in ('line', 'circle'):
        return None, f'unknown formation {kind!r}'
    out = copy.deepcopy(cfg)
    T, C = out['trajectory'], out['controller']
    x_half, y_half = (float(v) for v in T.get('view_half_m', [1.2, 0.6]))
    vz_lim = min(float(C['vz_up_max']), float(C['vz_down_max']))
    h = float(m.get('height_m', T['height_m']))
    A = float(m.get('amplitude_m', T.get('wave_amplitude_m', 0.0)))
    if not (HEIGHT_RANGE_M[0] <= h - A and h + A <= HEIGHT_RANGE_M[1]):
        return None, (f'height {h:.2f} m with wave +-{A:.2f} m leaves {HEIGHT_RANGE_M[0]:.2f}-{HEIGHT_RANGE_M[1]:.2f} m')
    T['formation'], T['height_m'], T['wave_amplitude_m'] = kind, h, A
    if kind == 'circle':
        r = float(m.get('radius_m', T['radius_m']))
        if r > min(x_half, y_half) + 1e-6:
            return None, f'radius {r:.2f} m does not fit the camera view ( max {min(x_half, y_half):.2f} m )'
        if n_drones > 1 and 2 * r * math.sin(math.pi / n_drones) < MIN_SEPARATION_M:
            return None, (f'radius {r:.2f} m puts {n_drones} drones closer than {MIN_SEPARATION_M} m: '
                          f'use at least {MIN_SEPARATION_M / (2 * math.sin(math.pi / n_drones)):.2f} m')
        speeds = [float(v) for v in (T.get('circle_speeds_mps') or [])] or [float(T['speed_mps'])]
        crests = int(T.get('wave_crests_per_lap', 3))
        if A > 0:
            crests = min(crests, int(vz_lim * r / (A * max(speeds))))
            if crests < 1:
                return None, (f'wave +-{A:.2f} m on radius {r:.2f} m climbs faster than the controller allows '
                              f'( {vz_lim:.2f} m/s ) even with one crest per lap: smaller amplitude or bigger radius')
        T['radius_m'], T['centre_m'], T['wave_crests_per_lap'] = r, [0.0, 0.0], crests
    else:
        s = float(m.get('spacing_m', 0.6))
        P = float(m.get('period_s', 6.0))
        if n_drones > 1 and s < MIN_SEPARATION_M - 1e-6:
            return None, f'spacing {s:.2f} m is below the {MIN_SEPARATION_M} m minimum'
        if (n_drones - 1) * s / 2 > x_half + 1e-6:
            return None, (f'{n_drones} drones {s:.2f} m apart make a {(n_drones - 1) * s:.2f} m line, the camera view '
                          f'is {2 * x_half:.2f} m wide: use at most {2 * x_half / max(1, n_drones - 1):.2f} m')
        if A * 2 * math.pi / P > vz_lim:
            return None, (f'wave +-{A:.2f} m every {P:.1f} s needs {A * 2 * math.pi / P:.2f} m/s vertical speed, the '
                          f'controller allows {vz_lim:.2f}: smaller amplitude or longer period '
                          f'( >= {A * 2 * math.pi / vz_lim:.1f} s )')
        T['line_spacing_m'], T['wave_period_s'] = s, P
    return out, None


def describe(cfg, n_drones):
    T = cfg['trajectory']
    if T.get('formation') == 'line':
        return (f'Line formation: {n_drones} drones {T["line_spacing_m"]:.2f} m apart at {T["height_m"]:.2f} m, '
                f'wave +-{T["wave_amplitude_m"]:.2f} m every {T["wave_period_s"]:.1f} s, '
                f'{int(T.get("line_wave_periods", 3))} waves')
    speeds = [float(v) for v in (T.get('circle_speeds_mps') or [])] or [float(T['speed_mps'])]
    return (f'Circle formation: {n_drones} drones, radius {T["radius_m"]:.2f} m at {T["height_m"]:.2f} m, '
            f'wave +-{T["wave_amplitude_m"]:.2f} m ( {int(T.get("wave_crests_per_lap", 3))} crests per lap ), {len(speeds)} laps at '
            f'{" / ".join(f"{v * 100:.0f}" for v in speeds)} cm/s')
