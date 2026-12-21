#!/usr/bin/env python3
import glob
import os
import re
import sys
import time

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import numpy as np

SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600']
TEXT2, GRID = '#6b6b6b', '#e6e6e6'
WINDOW_S = 60.0


def read(path):
    try:
        with open(path) as f:
            hdr = f.readline().strip().split(',')
            rows = [l.rstrip('\n').split(',') for l in f]
    except OSError:
        return None
    rows = [r for r in rows if len(r) == len(hdr)][::5]
    if len(rows) < 3:
        return None
    d = {}
    for j, h in enumerate(hdr):
        col = [r[j] for r in rows]
        try:
            d[h] = np.array([float(v) if v not in ('', 'nan') else np.nan for v in col])
        except ValueError:
            d[h] = np.array(col)
    return d


def style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors=TEXT2, labelsize=8)


def main():
    run = sys.argv[1]
    plt.ion()
    fig = plt.figure(figsize=(13, 7.5))
    fig.canvas.manager.set_window_title('Pluto swarm SITL - live errors')
    gs = fig.add_gridspec(4, 2, width_ratios=[1, 1.5])
    top = fig.add_subplot(gs[:3, 0])
    info = fig.add_subplot(gs[3, 0])
    hax = [fig.add_subplot(gs[i, 1]) for i in range(3)]
    eax = fig.add_subplot(gs[3, 1])
    while plt.fignum_exists(fig.number):
        files = sorted(glob.glob(os.path.join(run, '*_gt.csv')))
        data = {}
        for f in files:
            n = re.search(r'_(drone\d+)_gt\.csv$', f).group(1)
            g = read(f)
            if g is not None:
                data[n] = g
        top.cla(); info.cla(); eax.cla()
        for a in hax:
            a.cla()
        t_now = max((g['t'][-1] for g in data.values()), default=time.time())
        lines = []
        for n in sorted(data):
            g = data[n]
            i = int(n.replace('drone', '')) - 1
            c = SERIES[i % 4]
            air = np.isin(g['state'], ('CLIMB', 'HOLD', 'MISSION', 'LAND'))
            top.plot(g['ry'][air], g['rx'][air], color='#9c9c9c', lw=0.9, ls='--')
            top.plot(g['gt_y'][air], g['gt_x'][air], color=c, lw=1.6, label=n)
            top.plot(g['gt_y'][-1], g['gt_x'][-1], 'o', color=c, ms=8, mec='white', mew=2)
            w = g['t'] > t_now - WINDOW_S
            tt = g['t'][w] - t_now
            ax = hax[min(i, 2)] if len(data) <= 3 else None
            tr = np.sqrt((g['gt_x'] - g['rx']) ** 2 + (g['gt_y'] - g['ry']) ** 2 + (g['gt_h'] - g['rh']) ** 2)
            tr[~air] = np.nan
            eax.plot(tt, 100 * tr[w], color=c, lw=1.3, label=n)
            fl = g['state'] == 'MISSION'
            cur = 100 * tr[-1] if air[-1] else float('nan')
            mx = 100 * np.nanmax(tr[fl]) if fl.any() else float('nan')
            lines.append((c, f'{n}  {g["state"][-1]:8s}  traj err now {cur:4.1f} cm   max in mission {mx:4.1f} cm'))
        for k, pair in enumerate((('drone1', 'drone2'), ('drone3', 'drone4'))):
            a = hax[k]
            for n in pair:
                if n not in data:
                    continue
                g = data[n]
                c = SERIES[int(n[-1]) - 1]
                w = g['t'] > t_now - WINDOW_S
                tt = g['t'][w] - t_now
                a.plot(tt, g['rh'][w], color=c, lw=0.9, ls='--')
                a.plot(tt, g['gt_h'][w], color=c, lw=1.6, label=f'{n} (dashed = plan)')
            a.set_ylabel('height (m)', fontsize=8, color=TEXT2)
            a.legend(loc='upper left', fontsize=7, frameon=False, ncol=2)
            a.set_xlim(-WINDOW_S, 0)
            style(a)
        a = hax[2]
        for n in sorted(data):
            g = data[n]
            c = SERIES[int(n[-1]) - 1]
            w = g['t'] > t_now - WINDOW_S
            a.plot(g['t'][w] - t_now, 100 * np.hypot(g['gt_x'] - g['rx'], g['gt_y'] - g['ry'])[w], color=c, lw=1.2)
        a.set_ylabel('x/y error (cm)', fontsize=8, color=TEXT2)
        a.set_xlim(-WINDOW_S, 0)
        style(a)
        eax.axhline(10, color='#c0392b', lw=1, ls=':')
        eax.text(-WINDOW_S + 1, 10.3, '10 cm limit', color='#6b6b6b', fontsize=7)
        eax.set_ylabel('TRUE trajectory\nerror (cm)', fontsize=8, color=TEXT2)
        eax.set_xlabel('time (s, 0 = now)', fontsize=8, color=TEXT2)
        eax.set_xlim(-WINDOW_S, 0)
        eax.set_ylim(0, 15)
        style(eax)
        top.set_aspect('equal', adjustable='datalim')
        top.set_xlabel('camera y (m)', fontsize=8, color=TEXT2)
        top.set_ylabel('camera x (m)', fontsize=8, color=TEXT2)
        top.set_title('top view: ground truth (dashed = plan)', fontsize=9, color=TEXT2, loc='left')
        top.legend(loc='upper right', fontsize=7, frameon=False)
        style(top)
        info.axis('off')
        for k, (c, s) in enumerate(lines):
            info.text(0.0, 0.85 - 0.22 * k, s, color='#1f1f1f', fontsize=8.5, family='monospace', transform=info.transAxes)
            info.plot([-0.04], [0.88 - 0.22 * k], 's', color=c, transform=info.transAxes, clip_on=False)
        if not data:
            info.text(0, 0.5, 'waiting for the drones ...', fontsize=10, color=TEXT2)
        fig.tight_layout()
        plt.pause(2.0)


if __name__ == '__main__':
    main()
