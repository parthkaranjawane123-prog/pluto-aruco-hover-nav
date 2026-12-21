#!/usr/bin/env python3
import argparse
import glob
import json
import math
import os
import re
import sys

import numpy as np

FAULTS = {1: 'fence/diverge', 2: 'ceiling', 4: 'blind', 8: 'tilt', 16: 'no-lift', 32: 'battery'}
FLY = ('RAMP', 'CLIMB', 'HOLD', 'MISSION', 'STREAM', 'LAND')


def load_csv(path):
    with open(path) as f:
        hdr = f.readline().strip().split(',')
        rows = [l.rstrip('\n').split(',') for l in f if l.strip()]
    out = {}
    for j, h in enumerate(hdr):
        col = [r[j] if j < len(r) else '' for r in rows]
        try:
            out[h] = np.array([float(v) if v not in ('', 'nan') else np.nan for v in col])
        except ValueError:
            out[h] = np.array(col)
    return out


def rms(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a * a))) if a.size else float('nan')


def amax(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return float(np.max(np.abs(a))) if a.size else float('nan')


def lag_s(ref, act, dt, max_lag=1.5):
    r, a = ref - np.nanmean(ref), act - np.nanmean(act)
    if np.nanstd(r) < 1e-3:
        return float('nan')
    n = int(max_lag / dt)
    best, bl = -1e9, 0
    for k in range(-n, n + 1):
        if k >= 0:
            c = np.nansum(r[:len(r) - k] * a[k:])
        else:
            c = np.nansum(r[-k:] * a[:len(a) + k])
        if c > best:
            best, bl = c, k
    return bl * dt


def drone_metrics(d, steady, gt=None):
    st = d['state']
    tau = d['tau']
    m = {}
    mis = (st == 'MISSION') & (tau >= steady[0]) & (tau <= steady[1])
    m['mission_samples'] = int(mis.sum())
    ex, ey, eh = d['x'] - d['rx'], d['y'] - d['ry'], d['h'] - d['rh']
    exy = np.hypot(ex, ey)
    m['xy_rms_cm'] = 100 * rms(exy[mis])
    m['xy_max_cm'] = 100 * amax(exy[mis])
    m['h_rms_cm'] = 100 * rms(eh[mis])
    m['h_max_cm'] = 100 * amax(eh[mis])
    tr = np.sqrt(ex ** 2 + ey ** 2 + eh ** 2)
    allm = st == 'MISSION'
    m['traj_err_rms_cm'] = 100 * rms(tr[mis])
    m['traj_err_p95_cm'] = 100 * float(np.nanpercentile(tr[mis], 95)) if mis.any() else float('nan')
    m['traj_err_max_cm'] = 100 * amax(tr[mis])
    m['traj_err_rms_incl_move_cm'] = 100 * rms(tr[allm])
    t = d['t']
    if mis.sum() > 5:
        dt = np.median(np.diff(t[mis]))
        sp = np.hypot(np.gradient(d['rx'][mis], dt), np.gradient(d['ry'][mis], dt))
        mv = sp > 0.02
        m['xy_rms_moving_cm'] = 100 * rms(exy[mis][mv]) if mv.sum() > 5 else float('nan')
        rh, h = d['rh'][mis], d['h'][mis]
        if np.nanstd(rh) > 0.01:
            m['wave_amp_ratio'] = float(np.nanstd(h) / np.nanstd(rh))
            m['wave_lag_ms'] = 1000 * lag_s(rh, h, dt)
        rl, pt = d['roll'][mis], d['pitch'][mis]
        m['stick_dev_rms_rc'] = rms(np.hypot(rl - 1500, pt - 1500))
        m['stick_step_p95_rc'] = float(np.nanpercentile(np.hypot(np.diff(rl), np.diff(pt)), 95))
        ax, ay = np.gradient(d['vx'][mis], dt), np.gradient(d['vy'][mis], dt)
        m['acc_xy_rms_mps2'] = rms(np.hypot(ax, ay))
    fly = np.isin(st, FLY)
    m['pose_age_p50_ms'] = 1000 * float(np.nanmedian(d['pose_age'][fly])) if fly.any() else float('nan')
    m['pose_age_p95_ms'] = 1000 * float(np.nanpercentile(d['pose_age'][fly], 95)) if fly.any() else float('nan')
    air = np.isin(st, ('CLIMB', 'HOLD', 'MISSION'))
    m['throttle_mean'] = float(np.nanmean(d['thr'][air])) if air.any() else float('nan')
    m['throttle_at_ceiling_pct'] = 100 * float(np.mean(d['thr'][air] >= 1898)) if air.any() else float('nan')
    m['worst_drop_cm'] = 100 * float(np.nanmax(np.clip(d['rh'][air] - d['h'][air], 0, None))) if air.any() else float('nan')
    yaw = d.get('cam_yaw_rel_deg')
    if yaw is not None and air.any() and np.isfinite(yaw[air]).any():
        m['heading_min_deg'], m['heading_max_deg'] = float(np.nanmin(yaw[air])), float(np.nanmax(yaw[air]))
    fault = int(np.nanmax(d['fault'])) if len(d['fault']) else 0
    m['faults'] = [v for k, v in FAULTS.items() if fault & k]
    m['states_seen'] = sorted(set(st.tolist()), key=lambda s: ['OFF', 'IDLE', *FLY, 'LANDED', 'KILLED'].index(s)
                              if s in ['OFF', 'IDLE', *FLY, 'LANDED', 'KILLED'] else 99)
    m['completed_landing'] = bool('LANDED' in st.tolist() or (st[-1] in ('OFF', 'IDLE') and 'LAND' in st.tolist()))
    if gt is not None:
        g = gt
        air_g = np.isin(g['state'], ('CLIMB', 'HOLD', 'MISSION'))
        lx, ly, lh = g['x'] - g['gt_x'], g['y'] - g['gt_y'], g['h'] - g['gt_h']
        m['loc_xy_rms_cm'] = 100 * rms(np.hypot(lx, ly)[air_g])
        m['loc_h_rms_cm'] = 100 * rms(lh[air_g])
        m['loc_xy_max_cm'] = 100 * amax(np.hypot(lx, ly)[air_g])
        if air_g.sum() > 50:
            tt = g['t'][air_g] - g['t'][air_g][0]
            m['loc_drift_cm_per_min'] = [100 * 60 * float(np.polyfit(tt, v[air_g], 1)[0]) for v in (lx, ly, lh)]
        gm = g['state'] == 'MISSION'
        m['true_xy_rms_cm'] = 100 * rms(np.hypot(g['gt_x'] - g['rx'], g['gt_y'] - g['ry'])[gm])
        m['true_h_rms_cm'] = 100 * rms((g['gt_h'] - g['rh'])[gm])
        gtr = np.sqrt((g['gt_x'] - g['rx']) ** 2 + (g['gt_y'] - g['ry']) ** 2 + (g['gt_h'] - g['rh']) ** 2)[gm]
        m['true_traj_err_rms_cm'] = 100 * rms(gtr)
        m['true_traj_err_max_cm'] = 100 * amax(gtr)
        pa = g['pose_age'][air_g]
        gap = pa > 0.25
        starts = np.flatnonzero(np.diff(np.r_[0, gap.astype(int)]) == 1)
        m['interruptions_gt250ms'] = int(len(starts))
        m['longest_interruption_s'] = float(np.nanmax(pa)) if pa.size else float('nan')
        m['blind_events_gt500ms'] = int(np.sum(np.diff(np.r_[0, (pa > 0.5).astype(int)]) == 1))
        m['injected_blackout'] = bool(np.nansum(g['blackout']) > 0)
    return m


def swarm_metrics(ds, gts, steady):
    names = sorted(ds)
    out = {}
    t0 = max(ds[n]['t'][0] for n in names)
    t1 = min(ds[n]['t'][-1] for n in names)
    if t1 <= t0:
        return out
    grid = np.arange(t0, t1, 0.2)
    def res(d, k):
        return np.interp(grid, d['t'], d[k])
    P = {n: np.stack([res(ds[n], 'x'), res(ds[n], 'y'), res(ds[n], 'h')], 1) for n in names}
    R = {n: np.stack([res(ds[n], 'rx'), res(ds[n], 'ry'), res(ds[n], 'rh')], 1) for n in names}
    tau = {n: res(ds[n], 'tau') for n in names}
    st_m = np.all([np.interp(grid, ds[n]['t'], (ds[n]['state'] == 'MISSION').astype(float)) > 0.5 for n in names], 0)
    tau_c = np.mean([tau[n] for n in names], 0)
    mis = st_m & (tau_c >= steady[0]) & (tau_c <= steady[1])
    air = np.all([np.isin(np.array(ds[n]['state'])[np.clip(np.searchsorted(ds[n]['t'], grid), 0, len(ds[n]['t']) - 1)],
                          ('CLIMB', 'HOLD', 'MISSION', 'LAND')) for n in names], 0)
    seps, seps_m = [], []
    sp_err = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d = np.linalg.norm(P[a] - P[b], axis=1)
            dr = np.linalg.norm(R[a] - R[b], axis=1)
            seps.append(d[air] if air.any() else d)
            if mis.any():
                seps_m.append(d[mis])
                if np.nanmedian(dr[mis]) < 0.75:
                    sp_err.append((d - dr)[mis])
    allsep = np.concatenate(seps) if seps else np.array([np.nan])
    out['min_separation_est_m'] = float(np.nanmin(allsep)) if allsep.size else float('nan')
    out['min_separation_mission_m'] = float(np.nanmin(np.concatenate(seps_m))) if seps_m else float('nan')
    out['samples_below_0.30m'] = int(np.sum(allsep < 0.30))
    if sp_err:
        e = np.concatenate(sp_err)
        out['neighbour_spacing_err_rms_cm'] = 100 * rms(e)
        out['neighbour_spacing_err_max_cm'] = 100 * amax(e)
    if mis.sum() > 10:
        X = np.stack([P[n][mis] for n in names], 1)
        Rr = np.stack([R[n][mis] for n in names], 1)
        rr = np.linalg.norm(Rr[:, :, :2] - Rr[:, :, :2].mean(1, keepdims=True), axis=2)
        if np.nanstd(rr) < 0.02 and np.nanmean(rr) > 0.2:
            c = X[:, :, :2].mean(1, keepdims=True)
            r = np.linalg.norm(X[:, :, :2] - c, axis=2)
            out['circle_radius_err_rms_cm'] = 100 * rms(r - rr)
            ang = np.arctan2(X[:, :, 1] - c[:, :, 1], X[:, :, 0] - c[:, :, 0])
            angr = np.arctan2(Rr[:, :, 1] - Rr[:, :, 1].mean(1, keepdims=True), Rr[:, :, 0] - Rr[:, :, 0].mean(1, keepdims=True))
            da = (ang - angr + np.pi) % (2 * np.pi) - np.pi
            da = da - da.mean(1, keepdims=True)
            out['circle_angular_spacing_err_rms_deg'] = float(np.degrees(rms(da)))
        else:
            dxy = Rr[:, -1, :2] - Rr[:, 0, :2]
            u = dxy / np.linalg.norm(dxy, axis=1, keepdims=True)
            nrm = np.stack([-u[:, 1], u[:, 0]], 1)
            off = np.einsum('tnk,tk->tn', X[:, :, :2] - Rr[:, :, :2], nrm)
            out['line_straightness_rms_cm'] = 100 * rms(off)
        lags = []
        for n in names:
            rh, h = R[n][mis, 2], P[n][mis, 2]
            if np.nanstd(rh) > 0.01:
                lags.append(lag_s(rh, h, 0.2))
        if lags:
            out['wave_lag_mean_ms'] = 1000 * float(np.mean(lags))
            out['wave_lag_spread_ms'] = 1000 * float(np.max(lags) - np.min(lags))
        Eh = np.stack([P[n][mis, 2] - R[n][mis, 2] for n in names], 1)
        out['sync_height_err_spread_rms_cm'] = 100 * rms(Eh - Eh.mean(1, keepdims=True))
    if gts and len(gts) == len(names):
        g = {n: gts[n] for n in names}
        tg0 = max(g[n]['t'][0] for n in names)
        tg1 = min(g[n]['t'][-1] for n in names)
        gg = np.arange(tg0, tg1, 0.02)
        G = {n: np.stack([np.interp(gg, g[n]['t'], g[n][k]) for k in ('gt_x', 'gt_y', 'gt_h')], 1) for n in names}
        up = np.all([np.stack([G[n][:, 2] > 0.1]).ravel() for n in names], 0)
        ts = []
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = np.linalg.norm(G[a] - G[b], axis=1)
                anyup = (G[a][:, 2] > 0.1) | (G[b][:, 2] > 0.1)
                if anyup.any():
                    ts.append(d[anyup])
        if ts:
            out['min_separation_true_m'] = float(np.min(np.concatenate(ts)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--label', default=None)
    ap.add_argument('--json', default=None)
    ap.add_argument('--steady', default='2:1e9', help='mission-time window (tau, s) for the formation metrics')
    ap.add_argument('--stamp', default=None, help='only files with this stamp prefix')
    a = ap.parse_args()
    steady = tuple(float(v) for v in a.steady.split(':'))
    ds, gts = {}, {}
    for f in sorted(glob.glob(os.path.join(a.dir, '*_elq.csv'))):
        if a.stamp and not os.path.basename(f).startswith(a.stamp):
            continue
        n = re.search(r'_(drone\d+|pluto_\d+)_elq\.csv$', f).group(1)
        d = load_csv(f)
        if len(d['t']) < 5:
            continue
        ds[n] = d
        g = f.replace('_elq.csv', '_gt.csv')
        if os.path.isfile(g):
            gts[n] = load_csv(g)
    if not ds:
        sys.exit(f'no *_elq.csv in {a.dir}')
    res = {'label': a.label or os.path.basename(os.path.normpath(a.dir)), 'source': 'sim' if gts else 'real',
           'steady_window_s': list(steady), 'drones': {}, 'swarm': {}}
    for n in sorted(ds):
        res['drones'][n] = drone_metrics(ds[n], steady, gts.get(n))
    res['swarm'] = swarm_metrics(ds, gts, steady) if len(ds) > 1 else {}
    txt = json.dumps(res, indent=1, default=lambda o: None)
    if a.json:
        open(a.json, 'w').write(txt)
    print(txt)


if __name__ == '__main__':
    main()
