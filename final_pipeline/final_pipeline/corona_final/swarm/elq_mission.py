import math

import numpy as np


def circle(n, centre=(0.0, 0.0), radius=0.5, height=1.0, speed=0.08, laps=1.0, ramp_v=0.0, amp=0.12, freq=0.14,
           ramp_w=0.0, direction=1, slot0=0.0, wave_k=None, t_move=6.0):
    if wave_k is None:
        if radius <= 0 or speed <= 0:
            raise ValueError('circle radius and speed must be positive')
        wave_k = 2 * math.pi * freq * radius / speed * (1 if direction >= 0 else -1)
    out = []
    for i in range(n):
        a = slot0 + 2 * math.pi * i / n
        out.append(dict(m_type=1, m_cx=centre[0], m_cy=centre[1], m_h=height, m_r=radius, m_slot=a, m_dir=direction,
                        m_speed=speed, m_ramp_v=ramp_v, m_dur=laps, m_az=amp, m_f=freq,
                        m_wphase=math.atan2(math.sin(wave_k * a), math.cos(wave_k * a)), m_ramp_w=ramp_w, m_alat=0.0,
                        m_psi=0.0, m_t_move=t_move, m_id=i + 1))
    return out


def line(n, centre=(0.0, 0.0), spacing=0.6, psi=0.0, height=1.0, duration=40.0, amp=0.12, freq=0.14, ramp_w=4.0,
         lat_amp=0.0, t_move=6.0):
    out = []
    for i in range(n):
        s = (i - (n - 1) / 2.0) * spacing
        ph = -2 * math.pi * i / n
        out.append(dict(m_type=2, m_cx=centre[0], m_cy=centre[1], m_h=height, m_r=0.0, m_slot=s, m_dir=1, m_speed=0.0,
                        m_ramp_v=0.0, m_dur=duration, m_az=amp, m_f=freq,
                        m_wphase=math.atan2(math.sin(ph), math.cos(ph)), m_ramp_w=ramp_w, m_alat=lat_amp, m_psi=psi,
                        m_t_move=t_move, m_id=i + 1))
    return out


def _si(t, T, d):
    if T <= 0 or t >= T:
        return 1.0 if d == 0 else 0.0
    if t <= 0:
        return 0.0
    k = math.pi / T
    return (0.5 - 0.5 * math.cos(k * t), 0.5 * k * math.sin(k * t), 0.5 * k * k * math.cos(k * t))[d]


def lap_time(m):
    if m['m_r'] < 0.01 or m['m_speed'] <= 0 or m['m_dur'] <= 0:
        return 0.0
    return m['m_dur'] * 2 * math.pi * m['m_r'] / m['m_speed']


def t_end(m):
    if int(m['m_type']) == 1:
        Tc = lap_time(m)
        return Tc + min(m['m_ramp_v'], Tc)
    return m['m_dur']


def evaluate(m, tau):
    Tend = t_end(m)
    tau = min(max(tau, 0.0), Tend)
    W, A, Trw = 2 * math.pi * m['m_f'], m['m_az'], min(m['m_ramp_w'], 0.5 * Tend)
    u = Tend - tau
    g0 = _si(tau, Trw, 0) * _si(u, Trw, 0)
    g1 = _si(tau, Trw, 1) * _si(u, Trw, 0) - _si(tau, Trw, 0) * _si(u, Trw, 1)
    g2 = _si(tau, Trw, 2) * _si(u, Trw, 0) - 2 * _si(tau, Trw, 1) * _si(u, Trw, 1) + _si(tau, Trw, 0) * _si(u, Trw, 2)
    if Tend <= 0:
        g0 = g1 = g2 = 0.0
    ph = W * tau + m['m_wphase']
    sn, cs = math.sin(ph), math.cos(ph)
    w0, w1, w2 = g0 * sn, g1 * sn + g0 * W * cs, g2 * sn + 2 * g1 * W * cs - g0 * W * W * sn
    p, v, a = np.zeros(3), np.zeros(3), np.zeros(3)
    p[2], v[2], a[2] = m['m_h'] + A * w0, A * w1, A * w2
    if int(m['m_type']) == 1:
        r = m['m_r']
        w = m['m_speed'] / max(r, 0.01)
        Tr = min(m['m_ramp_v'], lap_time(m))
        if Tr <= 0:
            s, sd, S = 1.0, 0.0, tau
        elif tau < Tr:
            k = math.pi / Tr
            s, sd, S = 0.5 - 0.5 * math.cos(k * tau), 0.5 * k * math.sin(k * tau), 0.5 * tau - 0.5 * math.sin(k * tau) / k
        elif tau > Tend - Tr:
            uu, k = Tend - tau, math.pi / Tr
            s, sd = 0.5 - 0.5 * math.cos(k * uu), -0.5 * k * math.sin(k * uu)
            S = (Tend - Tr) - (0.5 * uu - 0.5 * math.sin(k * uu) / k)
        else:
            s, sd, S = 1.0, 0.0, 0.5 * Tr + (tau - Tr)
        dr = 1.0 if m['m_dir'] >= 0 else -1.0
        th, thd, thdd = m['m_slot'] + dr * w * S, dr * w * s, dr * w * sd
        c, sn2 = math.cos(th), math.sin(th)
        p[0], p[1] = m['m_cx'] + r * c, m['m_cy'] + r * sn2
        v[0], v[1] = -r * thd * sn2, r * thd * c
        a[0], a[1] = -r * thdd * sn2 - r * thd * thd * c, r * thdd * c - r * thd * thd * sn2
    else:
        cp, sp, L = math.cos(m['m_psi']), math.sin(m['m_psi']), m['m_alat']
        p[0] = m['m_cx'] + m['m_slot'] * cp - L * w0 * sp
        p[1] = m['m_cy'] + m['m_slot'] * sp + L * w0 * cp
        v[0], v[1] = -L * w1 * sp, L * w1 * cp
        a[0], a[1] = -L * w2 * sp, L * w2 * cp
    return p, v, a


def min_separation(missions, dt=0.05):
    T = max(t_end(m) for m in missions)
    best = 1e9
    for t in np.arange(0, T + dt, dt):
        P = [evaluate(m, t)[0] for m in missions]
        for i in range(len(P)):
            for j in range(i + 1, len(P)):
                best = min(best, float(np.linalg.norm(P[i] - P[j])))
    return best


def transit_separation(starts, goals, min_sep=0.5, n=60):
    S = np.asarray(starts, float); G = np.asarray(goals, float); m = len(S)
    if m < 2:
        return 1e9, 1e9
    i, j = np.triu_indices(m, 1)
    progress = np.linspace(0.0, 1.0, n + 1)[:, None, None]
    points = S[None, :, :] + progress * (G - S)[None, :, :]
    distances = np.linalg.norm(points[:, i] - points[:, j], axis=2).min(axis=0)
    floor = np.minimum(min_sep, np.linalg.norm(S[i] - S[j], axis=1))
    return float(distances.min()), float((distances - floor).min())


def _bounded_assignments(starts, goals):
    costs = np.sum((np.asarray(starts)[:, None, :] - np.asarray(goals)[None, :, :]) ** 2, axis=2)
    states = {0: (0.0, ())}
    for row in costs:
        nxt = {}
        for mask, (cost, perm) in states.items():
            for j, value in enumerate(row):
                if mask & (1 << j):
                    continue
                new = mask | (1 << j)
                item = (cost + value, perm + (j,))
                if new not in nxt or item[0] < nxt[new][0]:
                    nxt[new] = item
        states = nxt
    seed = states[(1 << len(goals)) - 1][1]
    yield seed
    for i in range(len(seed)):
        for j in range(i + 1, len(seed)):
            perm = list(seed)
            perm[i], perm[j] = perm[j], perm[i]
            yield tuple(perm)


def assign_slots(candidates, starts, min_sep=0.5):
    import itertools
    best = None
    for cand in candidates:
        goals_all = [evaluate(m, 0)[0][:2] for m in cand]
        permutations = (itertools.permutations(range(len(cand))) if len(cand) <= 4
                        else _bounded_assignments(starts, goals_all))
        for perm in permutations:
            goals = [goals_all[k] for k in perm]
            sep, margin = transit_separation(starts, goals, min_sep)
            length = float(sum(np.linalg.norm(np.asarray(g) - np.asarray(s)) for g, s in zip(goals, starts)))
            key = (round(margin, 3), round(sep, 3), -length)
            if best is None or key > best[0]:
                best = (key, [cand[k] for k in perm], sep, margin, length)
    return best[1], best[2], best[3], best[4]
