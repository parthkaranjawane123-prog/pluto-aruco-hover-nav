#!/usr/bin/env python3
import argparse
import csv
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'swarm'))
import elq_mission as M

ap = argparse.ArgumentParser()
ap.add_argument('drone')
ap.add_argument('--t0', type=float, required=True)
ap.add_argument('--mission', required=True)
ap.add_argument('--flight', required=True)
ap.add_argument('--camera', required=True)
ap.add_argument('--tag', type=int, required=True)
ap.add_argument('--out', default='.')
a = ap.parse_args()
nm, T0 = a.drone, a.t0
mis = json.load(open(a.mission))
TEND = M.t_end(mis)
RAMP = max(mis.get('m_ramp_v', 4.0), mis.get('m_ramp_w', 4.0))
rms = lambda v: float(math.sqrt(np.mean(np.square(v)))) * 100.0
R = {}

def log_for(t0):
    for f in sorted(glob.glob(os.path.join(a.flight, f'*{nm}_elq.csv'))):
        L = [l for l in open(f).read().split('\n')[1:] if l]
        if L and float(L[0].split(',')[0]) <= t0 <= float(L[-1].split(',')[0]):
            return f
    return sorted(glob.glob(os.path.join(a.flight, f'*{nm}_elq.csv')))[-1]


rows = [r for r in csv.DictReader(open(log_for(T0)))
        if T0 - 40 <= float(r['t']) <= T0 + TEND + 30]
phases, prev = [], None
for r in rows:
    if r['state'] != prev:
        phases.append((r['state'], round(float(r['t']) - T0, 2), r['fault'])); prev = r['state']
ms = [r for r in rows if r['state'] == 'MISSION' and 0 <= float(r['t']) - T0 <= TEND]
g = lambda k: np.array([float(r[k]) for r in ms])
R['phases'] = phases
R['onboard'] = dict(xy_rms_cm=rms(np.hypot(g('x') - g('rx'), g('y') - g('ry'))), h_rms_cm=rms(g('h') - g('rh')),
                    thr_median=float(np.median(g('thr'))), thr_max=float(g('thr').max()), n=len(ms))
vb = [float(r['vbat']) for r in rows if r['vbat'] not in ('nan', '')]
R['battery'] = dict(first=vb[0], lowest=min(vb), last=vb[-1]) if vb else None

cam = []
for l in open(a.camera):
    try:
        p = json.loads(l)
    except ValueError:
        continue
    for m in p.get('markers', []):
        if m.get('tag') == a.tag and m.get('tag_conf', 0) >= 0.8:
            x, y, z = m['xyz']
            cam.append((p.get('t_cap_pc', p['t_recv']) - T0, x, -y, z))
cam = np.array([c for c in cam if -40 <= c[0] <= TEND + 30])
t_ramp = next(t for st_, t, f_ in phases if st_ == 'RAMP')
pre = cam[(cam[:, 0] >= t_ramp - 6) & (cam[:, 0] <= t_ramp - 0.5), 3]
floor = float(np.median(pre))
cam[:, 3] -= floor
w = cam[(cam[:, 0] >= 0) & (cam[:, 0] <= TEND)]
ref = np.array([M.evaluate(mis, t)[0] for t in w[:, 0]])
exy = np.hypot(w[:, 1] - ref[:, 0], w[:, 2] - ref[:, 1]); eh = w[:, 3] - ref[:, 2]
cx, cy, r0 = mis['m_cx'], mis['m_cy'], mis['m_r']
rad = np.hypot(w[:, 1] - cx, w[:, 2] - cy) - r0
ang_f = np.arctan2(w[:, 2] - cy, w[:, 1] - cx); ang_r = np.arctan2(ref[:, 1] - cy, ref[:, 0] - cx)
along = np.angle(np.exp(1j * (ang_f - ang_r))) * r0
along *= mis.get('m_dir', 1)
steady = (w[:, 0] >= RAMP) & (w[:, 0] <= TEND - RAMP)
v_lin = mis['m_speed']
R['camera'] = dict(floor_m=floor, poses_per_s=len(w) / TEND, n=len(w),
                   xy_rms_cm=rms(exy), xy_p95_cm=float(np.percentile(exy, 95)) * 100, xy_max_cm=float(exy.max()) * 100,
                   h_rms_cm=rms(eh), h_p95_cm=float(np.percentile(np.abs(eh), 95)) * 100,
                   radial_mean_cm=float(rad.mean()) * 100, radial_rms_cm=rms(rad),
                   along_mean_cm=float(along[steady].mean()) * 100, along_rms_cm=rms(along[steady]),
                   along_lag_ms=-float(along[steady].mean()) / v_lin * 1000 if v_lin else None)
W = 2 * math.pi * mis['m_f']; s = w[steady]
A = np.c_[np.sin(W * s[:, 0]), np.cos(W * s[:, 0]), np.ones(len(s))]
ss, cc, h0 = np.linalg.lstsq(A, s[:, 3], rcond=None)[0]
ph = math.atan2(cc, ss); err = math.atan2(math.sin(ph - mis['m_wphase']), math.cos(ph - mis['m_wphase']))
R['wave'] = dict(amp_cm=math.hypot(ss, cc) * 100, planned_amp_cm=mis['m_az'] * 100, mean_h_m=float(h0),
                 phase_deg=math.degrees(ph), planned_deg=math.degrees(mis['m_wphase']), timing_ms=err / W * 1000)
R['mission'] = dict(centre=[cx, cy], radius=r0, speed=v_lin, laps=mis['m_dur'], height=mis['m_h'], amp=mis['m_az'],
                    freq=mis['m_f'], start_angle_deg=math.degrees(mis['m_slot']), duration_s=TEND)
os.makedirs(a.out, exist_ok=True)
json.dump(R, open(os.path.join(a.out, f'accuracy_{nm}.json'), 'w'), indent=1)

c, o, wv = R['camera'], R['onboard'], R['wave']
md = f"""# {nm} circle wave: accuracy

Mission: circle r {r0:.2f} m around ({cx:+.2f}, {cy:+.2f}), {v_lin:.2f} m/s, {mis['m_dur']:g} lap(s), height {mis['m_h']:.2f} m,
wave +-{mis['m_az'] * 100:.0f} cm at {mis['m_f']:.2f} Hz, {TEND:.1f} s, start at {math.degrees(mis['m_slot']):.0f} deg. T0 = {T0:.6f}.

| | Camera (independent) | Onboard estimate |
|---|---|---|
| x/y error RMS | **{c['xy_rms_cm']:.2f} cm** (p95 {c['xy_p95_cm']:.2f}, max {c['xy_max_cm']:.2f}) | {o['xy_rms_cm']:.2f} cm |
| Height error RMS | **{c['h_rms_cm']:.2f} cm** (p95 {c['h_p95_cm']:.2f}) | {o['h_rms_cm']:.2f} cm |
| Radius error | mean {c['radial_mean_cm']:+.2f} cm (+ = outside), RMS {c['radial_rms_cm']:.2f} cm | |
| Along the circle (steady part) | mean {c['along_mean_cm']:+.2f} cm (+ = ahead), RMS {c['along_rms_cm']:.2f} cm, i.e. {c['along_lag_ms']:+.0f} ms behind | |
| Height wave | {wv['amp_cm']:.1f} cm amplitude (planned {wv['planned_amp_cm']:.0f}), mean {wv['mean_h_m']:.3f} m, timing {wv['timing_ms']:+.0f} ms | |
| Throttle | | median {o['thr_median']:.0f}, max {o['thr_max']:.0f} (ceiling 1900) |

Camera: {c['poses_per_s']:.0f} poses/s, floor reading of the marker {c['floor_m']:.3f} m.
Battery: {R['battery']}.
Phases (s from T0): {' > '.join(f"{s_}{t:+.1f}" + (f"(fault {f_})" if f_ != '0' else '') for s_, t, f_ in phases if s_ != 'OFF')}
"""
open(os.path.join(a.out, f'accuracy_{nm}.md'), 'w').write(md)
print(md)

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
full = np.array([M.evaluate(mis, t)[0] for t in np.linspace(0, TEND, 800)])
fig, ax = plt.subplots(1, 2, figsize=(13, 5.5), facecolor='#1b1b1b')
for x_ in ax:
    x_.set_facecolor('#1b1b1b'); x_.tick_params(colors='#cccccc'); [sp.set_color('#666') for sp in x_.spines.values()]
    x_.grid(color='#333')
ax[0].plot(full[:, 0], full[:, 1], color='#e0e0e0', lw=1.2, label='planned')
ax[0].plot(w[:, 1], w[:, 2], color='#4cd964', lw=1.0, label='flown (camera)')
ax[0].set_aspect('equal'); ax[0].set_xlabel('x (m)', color='#ccc'); ax[0].set_ylabel('y (m)', color='#ccc')
ax[0].set_title(f'{nm}: top view, x/y RMS {c["xy_rms_cm"]:.2f} cm', color='#eee')
ax[0].legend(facecolor='#222', labelcolor='#ddd', edgecolor='#444')
ax[1].plot(w[:, 0], ref[:, 2], color='#e0e0e0', lw=1.2, label='planned')
ax[1].plot(w[:, 0], w[:, 3], color='#4cd964', lw=1.0, label='flown (camera)')
ax[1].set_xlabel('time from T0 (s)', color='#ccc'); ax[1].set_ylabel('height (m)', color='#ccc')
ax[1].set_title(f'height wave, RMS {c["h_rms_cm"]:.2f} cm', color='#eee')
ax[1].legend(facecolor='#222', labelcolor='#ddd', edgecolor='#444')
fig.tight_layout(); fig.savefig(os.path.join(a.out, f'circle_{nm}.png'), dpi=110, facecolor=fig.get_facecolor())
print('wrote', os.path.join(a.out, f'accuracy_{nm}.md'), 'and circle_' + nm + '.png')
