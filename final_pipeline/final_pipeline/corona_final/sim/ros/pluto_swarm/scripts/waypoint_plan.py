import copy
import json
import os
from pathlib import Path

import numpy as np
import yaml

from smoothing import time_parameterize


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_config(params_path, mission_path):
    params = yaml.safe_load(Path(params_path).read_text()) or {}
    mission = yaml.safe_load(Path(mission_path).read_text()) or {}
    cfg = _merge(params, mission)
    cfg['swarm_file'] = os.path.expanduser(cfg['swarm_file'])
    cfg['mission_type'] = 'formation' if 'formation' in mission else 'waypoints'
    if cfg['mission_type'] == 'waypoints' and not isinstance(mission.get('waypoints'), dict):
        raise ValueError(f"{mission_path}: needs 'waypoints:' (drone name or 'all' -> list of [x, y, z]) "
                         f"or 'formation:'")
    ctl = cfg['controller']
    lo, hi = cfg['height_limits']
    if cfg['takeoff_height'] < ctl['min_takeoff_height']:
        raise ValueError(f"takeoff_height {cfg['takeoff_height']} < controller.min_takeoff_height "
                         f"{ctl['min_takeoff_height']}")
    if lo <= ctl['land_height']:
        raise ValueError(f'height_limits lower bound {lo} must be above controller.land_height')
    if not lo <= cfg['takeoff_height'] <= hi:
        raise ValueError(f"takeoff_height {cfg['takeoff_height']} outside height_limits {cfg['height_limits']}")
    if cfg['vmax'] >= min(ctl['setpoint_speed_xy'], ctl['setpoint_speed_z']):
        raise ValueError('vmax must stay below control_sim.py setpoint speeds (controller.setpoint_speed_*), '
                         'otherwise the drones lag behind the plan and fall out of sync')
    for key in ('vmax', 'amax', 'alat', 'min_separation', 'arrive_tolerance', 'max_tracking_error'):
        if not float(cfg[key]) > 0:
            raise ValueError(f'{key} must be > 0')
    return cfg


class CameraModel:

    def __init__(self, k, width, height):
        self.fx, self.cx, self.fy, self.cy = float(k[0]), float(k[2]), float(k[4]), float(k[5])
        self.width, self.height = int(width), int(height)

    def pixel(self, x, y, depth):
        return self.fx * x / depth + self.cx, self.fy * y / depth + self.cy

    def extent(self, depth, margin_px):
        return ((margin_px - self.cx) * depth / self.fx, (self.width - margin_px - self.cx) * depth / self.fx,
                (margin_px - self.cy) * depth / self.fy, (self.height - margin_px - self.cy) * depth / self.fy)


def check_visible(points, ground_depth, camera, cfg, who):
    p = np.asarray(points, float).reshape(-1, 3)
    lo, hi = cfg['height_limits']
    if np.any(p[:, 2] < lo) or np.any(p[:, 2] > hi):
        raise ValueError(f'{who}: height outside height_limits {cfg["height_limits"]}')
    depth = ground_depth - p[:, 2]
    if np.any(depth <= 0):
        raise ValueError(f'{who}: above the camera')
    u, v = camera.pixel(p[:, 0], p[:, 1], depth)
    m = cfg['camera_margin_px']
    bad = (u < m) | (u > camera.width - m) | (v < m) | (v > camera.height - m)
    if np.any(bad):
        q = p[np.argmax(bad)]
        raise ValueError(f'{who}: [{q[0]:+.2f} {q[1]:+.2f} {q[2]:.2f}] is outside the camera view '
                         f'(camera_margin_px {m})')


def view_box(ground_depths, camera, cfg):
    return camera.extent(min(ground_depths) - cfg['height_limits'][1], cfg['camera_margin_px'])


def _segment_time(a, b, cfg):
    length = float(np.linalg.norm(b - a))
    if length <= 0.0:
        return 0.0, None
    result = {'curve': np.vstack([a, b]), 'curvature': np.zeros(2), 'fallback': True,
              'corners': [list(a), list(b)]}
    t, c, _v = time_parameterize(result, cfg)
    return float(t[-1]), (t, np.linalg.norm(c - a, axis=1) / length)


def make_leg(starts, goals, cfg, kind='straight'):
    starts, goals = np.asarray(starts, float), np.asarray(goals, float)
    timing = [_segment_time(a, b, cfg) for a, b in zip(starts, goals)]
    duration = max(d for d, _ in timing)
    tracks = []
    for a, b, (own, prof) in zip(starts, goals, timing):
        if prof is None:
            tracks.append((np.array([0.0, duration]), np.vstack([b, b])))
        else:
            tracks.append((prof[0] * duration / own, a + np.outer(prof[1], b - a)))
    return track_leg(tracks, kind)


def track_leg(tracks, kind):
    tracks = [(np.asarray(t, float), np.asarray(p, float).reshape(-1, 3)) for t, p in tracks]
    return dict(kind=kind, tracks=tracks, duration=max(float(t[-1]) for t, _ in tracks),
                starts=np.asarray([p[0] for _, p in tracks]), goals=np.asarray([p[-1] for _, p in tracks]))


def leg_positions(leg, elapsed):
    out = []
    for t, p in leg['tracks']:
        e = min(max(elapsed, 0.0), t[-1])
        out.append([np.interp(e, t, p[:, k]) for k in range(3)])
    return np.asarray(out)


def min_separation(plan, dt):
    if len(plan['names']) < 2:
        return float('inf')
    best = float(np.min(_pairwise(plan['takeoff'])))
    for leg in plan['legs']:
        for t in np.arange(0.0, leg['duration'] + dt, dt):
            best = min(best, float(np.min(_pairwise(leg_positions(leg, t)))))
    return best


def _pairwise(p):
    d = np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2)
    return d[np.triu_indices(len(p), 1)]


def takeoff_points(cfg, ground_xy):
    ground_xy = np.asarray(ground_xy, float).reshape(-1, 2)
    return np.column_stack([ground_xy, np.full(len(ground_xy), float(cfg['takeoff_height']))])


def waypoints_for(cfg, names, starts_xy):
    spec = cfg['waypoints']
    unknown = [k for k in spec if k != 'all' and k not in names]
    if unknown:
        raise ValueError(f'waypoints for drones that are not in the sim: {unknown} (sim has {names})')
    if cfg['frame'] not in ('relative', 'absolute'):
        raise ValueError("frame must be 'relative' or 'absolute'")
    out = {}
    for name, (x0, y0) in zip(names, starts_xy):
        raw = spec.get(name, spec.get('all'))
        if raw is None:
            raise ValueError(f"no waypoints for {name} (add '{name}:' or 'all:')")
        wp = np.asarray(raw, float).reshape(-1, 3)
        out[name] = wp + [x0, y0, 0.0] if cfg['frame'] == 'relative' else wp
    if len({len(w) for w in out.values()}) != 1:
        raise ValueError('every drone needs the same number of waypoints')
    return out


def make_plan(cfg, names, ground, camera):
    ground = np.asarray(ground, float).reshape(-1, 3)
    takeoff = takeoff_points(cfg, ground[:, :2])
    wps = waypoints_for(cfg, names, ground[:, :2])
    rows = [np.asarray([wps[n][k] for n in names]) for k in range(len(wps[names[0]]))]
    legs, prev = [], takeoff
    for row in rows:
        legs.append(make_leg(prev, row, cfg))
        prev = row
    plan = dict(names=list(names), takeoff=takeoff, legs=legs)
    validate(plan, ground, camera, cfg)
    return plan


def validate(plan, ground, camera, cfg):
    for i, name in enumerate(plan['names']):
        pts = [plan['takeoff'][i]] + [p for leg in plan['legs'] for p in leg['tracks'][i][1]]
        check_visible(pts, ground[i, 2], camera, cfg, name)
    plan['min_separation'] = min_separation(plan, cfg['tick_s'])
    if plan['min_separation'] < cfg['min_separation']:
        raise ValueError(f"planned drones come within {plan['min_separation']:.3f} m of each other "
                         f"(min_separation {cfg['min_separation']} m)")


def describe(plan):
    lines = [f"{len(plan['names'])} drones, {len(plan['legs'])} legs, "
             f"total {sum(l['duration'] for l in plan['legs']):.1f} s, "
             f"closest planned approach {plan['min_separation']:.3f} m"
             + (f", any-timing bound {plan['separation_bound']:.3f} m" if 'separation_bound' in plan else '')]
    for k, leg in enumerate(plan['legs']):
        lines.append(f'  leg {k + 1} ({leg["kind"]}): {leg["duration"]:5.1f} s')
        for name, g in zip(plan['names'], leg['goals']):
            lines.append(f'      {name:<9} -> [{g[0]:+.3f} {g[1]:+.3f} {g[2]:.3f}]')
    return '\n'.join(lines)


def write_plan(plan, directory, dt):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    data = dict(names=plan['names'], takeoff=plan['takeoff'].tolist(), min_separation=plan['min_separation'],
                legs=[dict(kind=l['kind'], duration=l['duration'], goals=l['goals'].tolist()) for l in plan['legs']])
    for key in ('assignment', 'separation_bound', 'flow'):
        if key in plan:
            data[key] = plan[key]
    (directory / 'plan.json').write_text(json.dumps(data, indent=2) + '\n')
    t0, samples = 0.0, {n: [] for n in plan['names']}
    for leg in plan['legs']:
        for t in np.arange(0.0, leg['duration'] + dt, dt):
            for name, p in zip(plan['names'], leg_positions(leg, min(t, leg['duration']))):
                samples[name].append([t0 + t, *p])
        t0 += leg['duration']
    for name, rows in samples.items():
        np.savetxt(directory / f'{name}.csv', np.asarray(rows).reshape(-1, 4), delimiter=',',
                   header='t,x_cam,y_cam,height', comments='', fmt='%.4f')
    return directory / 'plan.json'
