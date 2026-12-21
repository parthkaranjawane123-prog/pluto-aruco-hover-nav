import numpy as np


def resample(p, step):
    s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s, idx = np.unique(s, return_index=True)
    if len(s) == 1:
        return np.asarray(p)[[0]]
    q = np.unique(np.r_[np.arange(0, s[-1], step), s[-1]])
    return np.column_stack([np.interp(q, s, np.asarray(p)[idx, j]) for j in range(3)])


def distance_to_polyline(c, p):
    if len(p) == 1:
        return np.linalg.norm(c - p[0], axis=1)
    a, delta = p[:-1], np.diff(p, axis=0)
    denom = np.sum(delta*delta, axis=1)
    t = np.clip(np.sum((c[:, None]-a)*delta, axis=2) / np.maximum(denom, 1e-20), 0, 1)
    return np.min(np.linalg.norm(c[:, None]-a-t[:, :, None]*delta, axis=2), axis=1)


def basis(knots, degree, u):
    u = np.asarray(u)[:, None]
    b = ((u >= knots[:-1]) & (u < knots[1:])).astype(float)
    b[u[:, 0] == knots[-1], np.flatnonzero(knots < knots[-1])[-1]] = 1
    for p in range(1, degree+1):
        n = len(knots)-p-1
        left, right = knots[p:p+n]-knots[:n], knots[p+1:p+1+n]-knots[1:1+n]
        l = np.divide(u-knots[:n], left, out=np.zeros((len(u), n)), where=left > 0)
        r = np.divide(knots[p+1:p+1+n]-u, right, out=np.zeros((len(u), n)), where=right > 0)
        b = l*b[:, :n]+r*b[:, 1:n+1]
    return b


def operators(knots, u):
    n = len(knots)-4
    def diffop(k, p, count):
        out = np.zeros((count-1, count))
        for i in range(count-1):
            den = k[i+p+1]-k[i+1]
            if den > 0:
                out[i, i:i+2] = [-p/den, p/den]
        return out
    d1 = diffop(knots, 3, n)
    d2 = diffop(knots[1:-1], 2, n-1) @ d1
    return (basis(knots, 3, u), basis(knots[1:-1], 2, u) @ d1,
            basis(knots[2:-2], 1, u) @ d2)


def fit(knots, ud, data):
    b = basis(knots, 3, ud)
    a = b[:, 1:-1]
    rhs = data - b[:, :1]*data[0] - b[:, -1:]*data[-1]
    interior = np.linalg.lstsq(np.vstack([a, np.eye(a.shape[1])*np.sqrt(1e-9)]),
                              np.vstack([rhs, np.zeros((a.shape[1], 3))]), rcond=None)[0]
    return np.vstack([data[0], interior, data[-1]])


def curvature(d1, d2):
    return np.linalg.norm(np.cross(d1, d2), axis=1) / np.maximum(np.linalg.norm(d1, axis=1)**3, 1e-12)


def repair(x, gap=0.01):
    gap = min(gap, 0.5/(len(x)+1))
    x = np.sort(np.clip(x, gap, 1-gap))
    for i in range(1, len(x)):
        x[i] = max(x[i], x[i-1]+gap)
    if len(x) and x[-1] > 1-gap:
        x -= np.arange(1, len(x)+1)*(x[-1]-(1-gap))/len(x)
    return x


def smooth(p, cfg, rng):
    if len(p) < 2 or np.linalg.norm(np.diff(p, axis=0), axis=1).sum() < 1e-9:
        return {'curve': np.asarray(p), 'curvature': np.zeros(len(p)), 'fallback': False,
                'deviation': 0., 'ga_history': [], 'knots': [], 'controls': []}
    data = resample(p, cfg['cell']/2)
    ud = np.r_[0, np.cumsum(np.linalg.norm(np.diff(data, axis=0), axis=1))]; ud /= ud[-1]
    length0 = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    eps, km = cfg['corridor'], cfg['kappa_max']
    uga = np.linspace(0, 1, 200)
    def evaluate(inner):
        knots = np.r_[np.zeros(4), inner, np.ones(4)]
        controls = fit(knots, ud, data)
        m0, m1, m2 = operators(knots, uga)
        c = m0 @ controls
        kap = curvature(m1 @ controls, m2 @ controls)
        ds = np.linalg.norm(np.diff(c, axis=0), axis=1); length = max(ds.sum(), 1e-12)
        fidelity = np.mean(np.min(np.sum((data[:, None]-c)**2, axis=2), axis=1))/eps**2
        spacing = np.diff(np.r_[0, inner, 1])
        terms = [fidelity, np.sum(((kap[:-1]+kap[1:])/2)**2*ds)/length/km**2,
                 np.mean(np.maximum(0, kap*cfg['vmax']**2-cfg['alat'])**2)/cfg['alat']**2,
                 length/length0, np.var(spacing, ddof=1)/np.mean(spacing)**2]
        safe = max(0., distance_to_polyline(c, p).max()-eps)**2/eps**2
        value = np.dot(cfg['weights'], terms)+1e3*safe
        return float(value) if np.isfinite(value) else 1e30
    history = []
    for extra in range(4):
        ni = max(5, len(p)+2)+2*extra-4
        uniform = np.linspace(0, 1, ni+2)[1:-1]
        jd = np.arange(1, ni+1)*len(ud)/(ni+1)
        chord = np.interp(jd-1, np.arange(len(ud)), ud)
        pop = [repair(chord), repair(uniform)]
        pop += [repair(chord+rng.normal(0, .05, ni)) for _ in range(cfg['ga_population']-2)]
        pop = np.asarray(pop); costs = np.array([evaluate(x) for x in pop])
        history = []
        for generation in range(cfg['ga_generations']):
            order = np.argsort(costs); pop, costs = pop[order], costs[order]
            history.append(float(costs[0]))
            children = [pop[0].copy(), pop[1].copy()]
            def select():
                candidates = rng.choice(len(pop), 3, replace=False)
                return pop[candidates[np.argmin(costs[candidates])]]
            while len(children) < len(pop):
                a, b = select(), select()
                cut = rng.integers(1, ni) if ni > 1 else ni
                child = np.r_[a[:cut], b[cut:]]
                child += (rng.random(ni) < .2)*rng.normal(0, .03, ni)
                children.append(repair(child))
            pop = np.asarray(children)
            costs = np.r_[costs[:2], [evaluate(x) for x in pop[2:]]]
        inner = pop[np.argmin(costs)]; history.append(float(min(costs)))
        knots = np.r_[np.zeros(4), inner, np.ones(4)]
        controls = fit(knots, ud, data)
        m0, m1, m2 = operators(knots, np.linspace(0, 1, 300))
        def refinement(d):
            c = m0 @ d; kap = curvature(m1 @ d, m2 @ d)
            dev = distance_to_polyline(c, p)
            ds = np.linalg.norm(np.diff(c, axis=0), axis=1)
            value = (100*np.sum(np.maximum(0, (kap[:-1]+kap[1:])/2-km)**2*ds)
                     + 1e3*np.mean(np.maximum(0, dev-.9*eps)**2)/eps**2
                     + 5*np.mean(np.min(np.sum((data[:, None]-c)**2, axis=2), axis=1))/eps**2)
            return value, kap, dev
        best, kap, dev = refinement(controls); step = .25*cfg['cell']
        for _ in range(cfg['refine_iterations']):
            violating = (kap > .98*km) | (dev > .9*eps)
            affected = np.flatnonzero(np.any(m0[violating] > 1e-3, axis=0))
            improved = False
            for j in affected:
                if j == 0 or j == len(controls)-1:
                    continue
                for axis in range(3):
                    for sign in (-1, 1):
                        trial = controls.copy(); trial[j, axis] += sign*step
                        value, kt, dt = refinement(trial)
                        if value < best-1e-12:
                            controls, best, kap, dev, improved = trial, value, kt, dt, True
            if not improved:
                step /= 2
            if not np.any(violating) or step < 1e-3*cfg['cell']:
                break
        m0, m1, m2 = operators(knots, np.linspace(0, 1, 1200))
        c = m0 @ controls; kap = curvature(m1 @ controls, m2 @ controls)
        dev = distance_to_polyline(c, p)
        bound = np.max(np.maximum(dev[:-1], dev[1:]) + np.linalg.norm(np.diff(c, axis=0), axis=1)/2)
        if bound <= eps:
            return {'curve': c, 'curvature': kap, 'deviation': float(bound),
                    'fallback': False, 'ga_history': history, 'knots': knots.tolist(),
                    'controls': controls.tolist()}
    c = resample(p, .01)
    return {'curve': c, 'curvature': np.zeros(len(c)), 'deviation': 0.,
            'fallback': True, 'ga_history': history, 'knots': [], 'controls': [],
            'corners': p.tolist()}


def time_parameterize(result, cfg):
    c = result['curve']; kap = result['curvature']
    if len(c) < 2:
        return np.array([0.]), c, np.zeros(len(c))
    ds = np.linalg.norm(np.diff(c, axis=0), axis=1)
    keep = np.r_[True, ds > 1e-10]; c, kap = c[keep], kap[keep]
    ds = np.linalg.norm(np.diff(c, axis=0), axis=1)
    v = np.minimum(cfg['vmax'], np.sqrt(cfg['alat']/np.maximum(kap, 1e-9)))
    v[0] = v[-1] = 0.
    if result['fallback']:
        chunks = []
        corners = np.asarray(result['corners'])
        for a, b in zip(corners[:-1], corners[1:]):
            q = np.linspace(a, b, max(3, int(np.ceil(np.linalg.norm(b-a)/.01))+1))
            chunks.append(q[:-1])
        c = np.vstack(chunks+[corners[-1:]])
        v = np.full(len(c), cfg['vmax'])
        for corner in corners:
            v[np.argmin(np.linalg.norm(c-corner, axis=1))] = 0.
        ds = np.linalg.norm(np.diff(c, axis=0), axis=1)
    for i in range(1, len(v)):
        v[i] = min(v[i], np.sqrt(v[i-1]**2+2*cfg['amax']*ds[i-1]))
    for i in range(len(v)-2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i+1]**2+2*cfg['amax']*ds[i]))
    if np.any(v[:-1]+v[1:] <= 0):
        raise ValueError('Degenerate speed profile')
    t = np.r_[0., np.cumsum(2*ds/(v[:-1]+v[1:]))]
    return t, c, v
