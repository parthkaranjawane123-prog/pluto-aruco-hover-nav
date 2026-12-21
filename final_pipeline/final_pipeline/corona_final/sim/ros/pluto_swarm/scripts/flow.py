from collections import deque
from itertools import product
import numpy as np


def segment_hits_box(a, b, box):
    lo, hi = 0.0, 1.0
    for k in range(3):
        delta = b[k] - a[k]
        if abs(delta) < 1e-12:
            if a[k] < box[k] or a[k] > box[k + 3]:
                return False
        else:
            t0, t1 = (box[k] - a[k]) / delta, (box[k + 3] - a[k]) / delta
            lo, hi = max(lo, min(t0, t1)), min(hi, max(t0, t1))
            if lo > hi:
                return False
    return True


def plan_flow(starts, goals, cfg):
    starts, goals = np.asarray(starts, float), np.asarray(goals, float)
    cell = cfg['cell']
    spacing = np.array([cell, cell, cfg.get('cell_z', cell)], float)
    bounds = np.asarray(cfg['bounds'], float)
    origin = starts[0]
    points = np.vstack([starts, goals])
    indices = np.rint((points - origin) / spacing).astype(int)
    if not np.allclose(origin + indices * spacing, points, atol=1e-9):
        raise ValueError('All starts and goals must lie on the same lattice')
    if np.any(points < bounds[:3]) or np.any(points > bounds[3:]):
        raise ValueError('Starts/goals outside planning bounds')
    inflate = cfg['obstacle_buffer'] + cfg['corridor']
    boxes = [np.asarray(b) + np.array([-inflate]*3 + [inflate]*3)
             for b in cfg['obstacles']]
    low = np.ceil((bounds[:3] - origin) / spacing - 1e-9).astype(int)
    high = np.floor((bounds[3:] - origin) / spacing + 1e-9).astype(int)
    cells = [c for c in product(*(range(a, b+1) for a, b in zip(low, high)))
             if not any(segment_hits_box(origin + np.array(c)*spacing,
                                         origin + np.array(c)*spacing, box) for box in boxes)]
    lookup = {c: i for i, c in enumerate(cells)}
    try:
        ids = [lookup[tuple(c)] for c in indices]
    except KeyError as exc:
        raise ValueError('A start/goal intersects an inflated obstacle') from exc
    n = len(starts)
    if len(set(ids[:n])) != n or len(set(ids[n:])) != n:
        raise ValueError('Duplicate start or goal')
    source, sink = 2*len(cells), 2*len(cells)+1
    adj = [[] for _ in range(sink+1)]
    def add(u, v, cost):
        adj[u].append([v, len(adj[v]), 1, cost, 1])
        adj[v].append([u, len(adj[u])-1, 0, -cost, 0])
    for c, i in lookup.items():
        add(2*i, 2*i+1, 0)
        for axis in range(3):
            for sign in (-1, 1):
                nb = list(c); nb[axis] += sign; nb = tuple(nb)
                if nb not in lookup:
                    continue
                a, b = origin + np.array(c)*spacing, origin + np.array(nb)*spacing
                if any(segment_hits_box(a, b, box) for box in boxes):
                    continue
                add(2*i+1, 2*lookup[nb], cfg['vertical_cost'] if axis == 2 else 1)
    for s in ids[:n]:
        add(source, 2*s, 0)
    for g in ids[n:]:
        add(2*g+1, sink, 0)
    cost = 0
    for _ in range(n):
        dist = [float('inf')]*len(adj); dist[source] = 0
        prev = [None]*len(adj)
        queue, queued = deque([source]), {source}
        while queue:
            u = queue.popleft(); queued.remove(u)
            for ei, (v, rev, cap, w, original) in enumerate(adj[u]):
                if cap and dist[u] + w < dist[v]:
                    dist[v], prev[v] = dist[u]+w, (u, ei)
                    if v not in queued:
                        queue.append(v); queued.add(v)
        if prev[sink] is None:
            raise ValueError(f'Only {_}/{n} vertex-disjoint paths exist')
        cost += dist[sink]
        v = sink
        while v != source:
            u, ei = prev[v]; e = adj[u][ei]
            e[2] -= 1; adj[v][e[1]][2] += 1; v = u
    paths, assignment = [], []
    for start in ids[:n]:
        c = start; visited = [c]
        while True:
            used = [e for e in adj[2*c+1] if e[4] and e[2] == 0]
            if len(used) != 1:
                raise RuntimeError('Invalid flow decomposition')
            dest = used[0][0]
            if dest == sink:
                break
            c = dest//2
            if c in visited:
                raise RuntimeError('Cycle in flow decomposition')
            visited.append(c)
        assignment.append(ids[n:].index(c))
        p = origin + np.asarray([cells[i] for i in visited])*spacing
        if len(p) > 2:
            keep = np.r_[True, np.any(np.abs(np.diff(np.diff(p, axis=0), axis=0)) > 1e-9, axis=1), True]
            p = p[keep]
        paths.append(p)
    return paths, assignment, {'cost': cost, 'cells': len(cells), 'flow': n}
