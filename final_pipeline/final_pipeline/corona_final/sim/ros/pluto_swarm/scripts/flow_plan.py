import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from flow import plan_flow, segment_hits_box
from smoothing import resample, smooth, time_parameterize
import waypoint_plan as wp


def vertical_spacing(cell, h0, h):
    dz = abs(h - h0)
    return cell if dz == 0 else dz / max(1, round(dz / cell))


def slots(cfg, n, centre_default):
    f = cfg['formation']
    cell = cfg['flow']['cell']
    h = float(f['height'])
    kind = f['type']
    if kind == 'points':
        pts = np.asarray(f['points'], float)
        if len(pts) != n:
            raise ValueError(f'formation.points has {len(pts)} points but the sim has {n} drones')
        xy = pts[:, :2]
    elif kind == 'circle':
        cx, cy = f.get('centre', centre_default)
        if 'radius' in f:
            r = float(f['radius'])
        else:
            if n < 2:
                raise ValueError('a circle needs at least 2 drones (or give formation.radius)')
            r = float(f.get('spacing', cell)) / (2.0 * math.sin(math.pi / n))
        a0 = math.radians(float(f.get('start_angle_deg', 0.0)))
        ang = a0 + 2.0 * math.pi * np.arange(n) / n
        xy = np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang)])
    else:
        spacing = float(f.get('spacing', cell))
        if abs(spacing / cell - round(spacing / cell)) > 1e-6 or round(spacing / cell) < 1:
            raise ValueError(f'formation.spacing {spacing} must be a multiple of flow.cell {cell}')
        cx, cy = f.get('centre', centre_default)
        if kind == 'line':
            off = (np.arange(n) - (n - 1) / 2.0) * spacing
            axis = f['axis']
            if axis not in ('x', 'y'):
                raise ValueError("formation.axis must be 'x' or 'y'")
            xy = np.column_stack([cx + off, np.full(n, cy)]) if axis == 'x' else np.column_stack([np.full(n, cx), cy + off])
        elif kind == 'grid':
            cols = int(f.get('columns', math.ceil(math.sqrt(n))))
            rows = math.ceil(n / cols)
            g = [((c - (cols - 1) / 2.0) * spacing, (r - (rows - 1) / 2.0) * spacing)
                 for r in range(rows) for c in range(cols)][:n]
            xy = np.asarray(g) + [cx, cy]
        else:
            raise ValueError("formation.type must be 'line', 'circle', 'grid' or 'points'")
    return np.column_stack([xy, np.full(n, h)])


def _shift_into(values, lo, hi, axis):
    if values.max() - values.min() > hi - lo:
        raise ValueError(f'the formation is {values.max() - values.min():.2f} m long in camera {axis}, the camera view '
                         f'at the top height is only {hi - lo:.2f} m: use fewer drones or a smaller spacing')
    return max(0.0, lo - values.min()) + min(0.0, hi - values.max())


def on_lattice(points, cell):
    d = (points[:, :2] - points[0, :2]) / cell
    return bool(np.all(np.abs(d - np.round(d)) <= 1e-6))


def nearest_nodes(targets, nodes, what):
    if len(nodes) < len(targets):
        raise ValueError(f'only {len(nodes)} free lattice nodes inside the camera view for {len(targets)} {what}')
    cost = np.linalg.norm(targets[:, None, :2] - nodes[None, :, :2], axis=2)
    rows, cols = linear_sum_assignment(cost)
    return nodes[cols[np.argsort(rows)]]


def lattice_nodes(origin, cell, box, z, obstacles, inflate):
    i0, i1 = math.ceil((box[0] - origin[0]) / cell), math.floor((box[1] - origin[0]) / cell)
    j0, j1 = math.ceil((box[2] - origin[1]) / cell), math.floor((box[3] - origin[1]) / cell)
    nodes = []
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            p = np.array([origin[0] + i * cell, origin[1] + j * cell, z])
            if not any(segment_hits_box(p, p, np.asarray(b) + np.r_[[-inflate] * 3, [inflate] * 3]) for b in obstacles):
                nodes.append(p)
    return np.asarray(nodes)


def separation_bound(curves, resolution):
    dense = [resample(c, resolution) for c in curves]
    best = float('inf')
    for i, a in enumerate(dense):
        for b in dense[i + 1:]:
            best = min(best, float(np.min(np.linalg.norm(a[:, None] - b[None], axis=2))) - resolution)
    return best


def make_plan(cfg, names, ground, camera):
    ground = np.asarray(ground, float).reshape(-1, 3)
    n, fl = len(names), cfg['flow']
    cell = fl['cell']
    if cell - 2 * fl['corridor'] < cfg['min_separation']:
        raise ValueError('flow.cell - 2*flow.corridor must be >= min_separation')
    takeoff = wp.takeoff_points(cfg, ground[:, :2])
    exact = slots(cfg, n, ground[:, :2].mean(axis=0))
    if n > 1 and float(np.min(wp._pairwise(exact))) < cfg['min_separation']:
        raise ValueError(f'formation slots are closer than min_separation {cfg["min_separation"]} m')
    h0, h = float(cfg['takeoff_height']), float(exact[0, 2])
    cell_z = vertical_spacing(cell, h0, h)

    vx0, vx1, vy0, vy1 = wp.view_box(ground[:, 2], camera, cfg)
    if 'centre' not in cfg['formation']:
        exact = exact + np.r_[_shift_into(exact[:, 0], vx0, vx1, 'x'), _shift_into(exact[:, 1], vy0, vy1, 'y'), 0.0]
    pad = fl['lattice_margin_cells'] * cell
    pts = np.vstack([takeoff, exact])
    box = (max(vx0, pts[:, 0].min() - pad), min(vx1, pts[:, 0].max() + pad),
           max(vy0, pts[:, 1].min() - pad), min(vy1, pts[:, 1].max() + pad))
    lo, hi = cfg['height_limits']
    for g in exact:
        if not (box[0] <= g[0] <= box[1] and box[2] <= g[1] <= box[3]):
            raise ValueError(f'slot [{g[0]:+.2f} {g[1]:+.2f}] is outside the camera view at the top height '
                             f'(view x {vx0:+.2f}..{vx1:+.2f}, y {vy0:+.2f}..{vy1:+.2f})')

    inflate = fl['obstacle_buffer'] + fl['corridor']
    exact_on_lattice = on_lattice(exact, cell)
    anchor = exact[0] if exact_on_lattice else np.r_[exact[:, :2].mean(axis=0), h]
    if exact_on_lattice:
        goals = exact
    else:
        goals = nearest_nodes(exact, lattice_nodes(anchor, cell, box, h, fl['obstacles'], inflate), 'slots')

    starts = nearest_nodes(takeoff, lattice_nodes(anchor, cell, box, h0, fl['obstacles'], inflate), 'drones')
    assembly = wp.make_leg(takeoff, starts, cfg, kind='assembly')

    fcfg = dict(fl, cell_z=cell_z, vmax=cfg['vmax'], amax=cfg['amax'], alat=cfg['alat'],
                min_separation=cfg['min_separation'], bounds=[box[0], box[2], lo, box[1], box[3], hi])
    paths, assignment, flow_info = plan_flow(starts, goals, fcfg)
    rng = np.random.default_rng(fl['seed'])
    tracks, curves = [], []
    for i, path in enumerate(paths):
        result = smooth(path, fcfg, rng)
        t, c, _v = time_parameterize(result, fcfg)
        if not (np.allclose(c[0], starts[i]) and np.allclose(c[-1], goals[assignment[i]])):
            raise ValueError(f'{names[i]}: smoothing changed a path endpoint')
        tracks.append((t, c))
        curves.append(c)
    flow_leg = wp.track_leg(tracks, kind='flow')
    legs = [assembly, flow_leg]
    if not exact_on_lattice:
        legs.append(wp.make_leg(flow_leg['goals'], exact[assignment], cfg, kind='settle'))

    plan = dict(names=list(names), takeoff=takeoff, legs=legs,
                assignment={names[i]: int(assignment[i]) for i in range(n)},
                flow=dict(flow_info, cell=cell, cell_z=cell_z, slots=exact.tolist(),
                          staging=None if exact_on_lattice else goals.tolist()))
    wp.validate(plan, ground, camera, cfg)
    plan['separation_bound'] = separation_bound(curves, fl['separation_resolution']) if n > 1 else float('inf')
    if plan['separation_bound'] < cfg['min_separation']:
        raise ValueError(f"paths may come within {plan['separation_bound']:.3f} m of each other "
                         f"(min_separation {cfg['min_separation']} m)")
    return plan
