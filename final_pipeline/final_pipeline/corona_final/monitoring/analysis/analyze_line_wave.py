#!/usr/bin/env python3
import csv
import glob
import json
import math
import os
import sys

import argparse

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
ROOT = os.path.join(REPO, 'logs', 'line_wave_20261127')
sys.path.insert(0, os.path.join(REPO, 'swarm'))
import elq_mission as M

ap = argparse.ArgumentParser()
ap.add_argument('--t0', type=float, default=1795723551.420824, help='shared start time (link log: "command start")')
ap.add_argument('--flight', default=os.path.join(ROOT, 'logs', 'flight'), help='folder with the *_droneN_elq.csv')
ap.add_argument('--camera', default=None, help='Shape Cam .jsonl (default: the one in ../logs/camera)')
ap.add_argument('--missions', default=os.path.join(ROOT, 'mission', 'missions_uploaded.json'))
ap.add_argument('--tags', default='3:drone1,5:drone2,7:drone3,6:drone4')
ap.add_argument('--out', default=os.path.join(ROOT, 'analysis_results.json'))
ARG = ap.parse_args()
T0 = ARG.t0
TAG = {int(k): v for k, v in (p.split(':') for p in ARG.tags.split(','))}
mis = json.load(open(ARG.missions))['missions']
T_END = M.t_end(next(iter(mis.values())))
RAMP = 4.0
rms = lambda v: float(math.sqrt(np.mean(np.square(v)))) * 100.0

out = {'T0': T0, 'mission_s': T_END, 'onboard': {}, 'camera': {}, 'sync': {}, 'phases': {}}

print('ONBOARD (estimate vs reference), wave part')
for nm in sorted(mis):
    rows = list(csv.DictReader(open(sorted(glob.glob(os.path.join(ARG.flight, f'*{nm}_elq.csv')))[-1])))
    ms = [r for r in rows if r['state'] == 'MISSION' and 0.0 <= float(r['t']) - T0 <= T_END]
    g = lambda k: np.array([float(r[k]) for r in ms])
    exy = np.hypot(g('x') - g('rx'), g('y') - g('ry')); eh = g('h') - g('rh'); thr = g('thr')
    phases = []; prev = None
    for r in rows:
        if r['state'] != prev:
            phases.append((r['state'], round(float(r['t']) - T0, 2), r['fault'])); prev = r['state']
    out['onboard'][nm] = dict(xy_rms_cm=rms(exy), h_rms_cm=rms(eh), thr_median=float(np.median(thr)), thr_max=float(thr.max()),
                              vbat_start=float(rows[0]['vbat']) if rows[0]['vbat'] != 'nan' else None, n=len(ms))
    out['phases'][nm] = phases
    print(f"  {nm}: x/y {rms(exy):.2f} cm  height {rms(eh):.2f} cm  throttle median {np.median(thr):.0f} max {thr.max():.0f}  ({len(ms)} samples)")

cam = {nm: [] for nm in mis}
for l in open(ARG.camera or glob.glob(os.path.join(ROOT, 'logs', 'camera', '*.jsonl'))[0]):
    try:
        p = json.loads(l)
    except ValueError:
        continue
    tc = p.get('t_cap_pc', p.get('t_recv'))
    for m in p.get('markers', []):
        nm = TAG.get(m.get('tag'))
        if nm and m.get('tag_conf', 0) >= 0.8:
            x, y, z = m['xyz']
            cam[nm].append((tc - T0, x, -y, z))
floor = {}
for nm, c in cam.items():
    c0 = np.array([r[3] for r in c if r[0] < min(q[0] for q in c) + 5.0])
    floor[nm] = float(np.median(c0))
    cam[nm] = [(t, x, y, z - floor[nm]) for t, x, y, z in c]
out['camera_floor_m'] = floor
print('camera floor reading (marker height on the floor), m:', {k: round(v, 3) for k, v in floor.items()})
print('CAMERA (raw Shape Cam position vs planned trajectory, height from each marker floor reading), wave part')
for nm, c in sorted(cam.items()):
    c = np.array([r for r in c if 0.0 <= r[0] <= T_END])
    ref = np.array([M.evaluate(mis[nm], t)[0] for t in c[:, 0]])
    exy = np.hypot(c[:, 1] - ref[:, 0], c[:, 2] - ref[:, 1]); eh = c[:, 3] - ref[:, 2]
    rate = len(c) / T_END
    out['camera'][nm] = dict(xy_rms_cm=rms(exy), xy_p95_cm=float(np.percentile(exy, 95)) * 100, h_rms_cm=rms(eh),
                             h_p95_cm=float(np.percentile(np.abs(eh), 95)) * 100, poses_per_s=rate, n=len(c),
                             h_flown_range_m=[float(c[:, 3].min()), float(c[:, 3].max())])
    print(f"  {nm}: x/y {rms(exy):.2f} cm (p95 {np.percentile(exy, 95) * 100:.2f})  height {rms(eh):.2f} cm "
          f"(p95 {np.percentile(np.abs(eh), 95) * 100:.2f})  flown {c[:, 3].min():.2f}-{c[:, 3].max():.2f} m  {rate:.0f} poses/s")

W = 2 * math.pi * next(iter(mis.values()))['m_f']
print('SYNC (camera height, sine fit at the wave frequency, steady part)')
fit = {}
for nm, c in sorted(cam.items()):
    c = np.array([r for r in c if RAMP <= r[0] <= T_END - RAMP])
    A = np.c_[np.sin(W * c[:, 0]), np.cos(W * c[:, 0]), np.ones(len(c))]
    s, co, h0 = np.linalg.lstsq(A, c[:, 3], rcond=None)[0]
    amp, ph = math.hypot(s, co), math.atan2(co, s)
    fit[nm] = (amp, ph)
    planned = mis[nm]['m_wphase']
    err = math.atan2(math.sin(ph - planned), math.cos(ph - planned))
    out['sync'][nm] = dict(amp_m=amp, phase_deg=math.degrees(ph), planned_deg=math.degrees(planned),
                           timing_error_ms=err / W * 1000, mean_h_m=float(h0))
    print(f"  {nm}: amplitude {amp * 100:.1f} cm (planned {mis[nm]['m_az'] * 100:.0f}), phase {math.degrees(ph):+.1f} deg "
          f"(planned {math.degrees(planned):+.0f}), timing {err / W * 1000:+.0f} ms, mean height {h0:.3f} m")
te = [v['timing_error_ms'] for v in out['sync'].values()]
out['sync_spread_ms'] = max(te) - min(te)
print(f"  spread of the timing errors between drones: {out['sync_spread_ms']:.0f} ms "
      f"(includes the camera's own latency, the same for all four)")
json.dump(out, open(ARG.out, 'w'), indent=1)
print('wrote', ARG.out)
