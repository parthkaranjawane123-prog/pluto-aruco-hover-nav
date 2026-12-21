#!/usr/bin/env python3
import argparse
import glob
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import metrics

SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600']
TEXT, TEXT2, GRID = '#1f1f1f', '#6b6b6b', '#e6e6e6'
PLAN = '#9c9c9c'


def style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color('#bdbdbd')
    ax.tick_params(colors=TEXT2, labelsize=8)
    ax.yaxis.label.set_color(TEXT2)
    ax.xaxis.label.set_color(TEXT2)


def load(dirpath):
    ds, gts = {}, {}
    for f in sorted(glob.glob(os.path.join(dirpath, '*_elq.csv'))):
        n = re.search(r'_(drone\d+)_elq\.csv$', f).group(1)
        d = metrics.load_csv(f)
        if len(d['t']) < 5:
            continue
        ds[n] = d
        g = f.replace('_elq.csv', '_gt.csv')
        if os.path.isfile(g):
            gts[n] = metrics.load_csv(g)
    return ds, gts


def color(n):
    return SERIES[(int(n.replace('drone', '')) - 1) % 4]


def mission_time(d):
    m = d['state'] == 'MISSION'
    return m, d['tau']


def gt_tau(g, d):
    m = d['state'] == 'MISSION'
    if m.sum() < 2:
        return np.full(len(g['t']), np.nan)
    return np.interp(g['t'], d['t'][m], d['tau'][m], left=np.nan, right=np.nan)


def flight(dirpath, title):
    ds, gts = load(dirpath)
    if not ds:
        sys.exit(f'no logs in {dirpath}')
    out = os.path.join(dirpath, 'plots')
    os.makedirs(out, exist_ok=True)
    sim = bool(gts)
    rows = 4 if sim else 3
    fig, axs = plt.subplots(rows, 1, figsize=(10, 2.3 * rows + 0.8), sharex=True)
    for n in sorted(ds):
        d = ds[n]
        m, tau = mission_time(d)
        ex, ey, eh = d['x'] - d['rx'], d['y'] - d['ry'], d['h'] - d['rh']
        c = color(n)
        axs[0].plot(tau[m], 100 * np.hypot(ex, ey)[m], color=c, lw=1.6, label=n)
        axs[1].plot(tau[m], 100 * eh[m], color=c, lw=1.6, label=n)
        axs[2].plot(tau[m], 100 * np.sqrt(ex ** 2 + ey ** 2 + eh ** 2)[m], color=c, lw=1.6, label=n)
        if sim and n in gts:
            g = gts[n]
            gm = g['state'] == 'MISSION'
            gt_t = gt_tau(g, d)
            tr = np.sqrt((g['gt_x'] - g['rx']) ** 2 + (g['gt_y'] - g['ry']) ** 2 + (g['gt_h'] - g['rh']) ** 2)
            axs[3].plot(gt_t[gm], 100 * tr[gm], color=c, lw=1.2, label=n)
            bo = gm & (g['blackout'] > 0)
            if bo.any():
                for a in axs:
                    a.axvspan(np.nanmin(gt_t[bo]), np.nanmax(gt_t[bo]), color=c, alpha=0.12, lw=0)
    axs[0].set_ylabel('x/y error (cm)')
    axs[1].set_ylabel('height error (cm)')
    axs[1].axhline(0, color='#bdbdbd', lw=0.8)
    axs[2].set_ylabel('trajectory error\n|est − plan| (cm)')
    if sim:
        axs[3].set_ylabel('TRUE trajectory error\n|truth − plan| (cm)')
    axs[-1].set_xlabel('mission time τ (s since common start T0; < 0 = move to slot)')
    for a in axs:
        style(a)
        a.axvline(0, color='#bdbdbd', lw=0.8, ls='--')
    axs[0].legend(loc='upper right', ncol=4, fontsize=8, frameon=False, labelcolor=TEXT)
    fig.suptitle(f'{title}: errors vs plan' + (' (shaded = injected pose blackout)' if sim and any(
        np.nansum(g['blackout']) > 0 for g in gts.values()) else ''), color=TEXT, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'errors.png'), dpi=130, facecolor='white')
    plt.close(fig)

    names = sorted(ds)
    fig = plt.figure(figsize=(12, 6.2))
    gs = fig.add_gridspec(len(names), 2, width_ratios=[1, 1.6])
    top = fig.add_subplot(gs[:, 0])
    for i, n in enumerate(names):
        d = ds[n]
        m, tau = mission_time(d)
        c = color(n)
        top.plot(d['ry'][m], d['rx'][m], color=PLAN, lw=1.0, ls='--')
        if sim and n in gts:
            g = gts[n]
            gm = g['state'] == 'MISSION'
            top.plot(g['gt_y'][gm], g['gt_x'][gm], color=c, lw=1.6, label=f'{n} (truth)')
        else:
            top.plot(d['y'][m], d['x'][m], color=c, lw=1.6, label=f'{n} (estimate)')
        ah = fig.add_subplot(gs[i, 1])
        ah.plot(tau[m], d['rh'][m], color=PLAN, lw=1.0, ls='--', label='plan')
        ah.plot(tau[m], d['h'][m], color=c, lw=1.6, label='estimate')
        if sim and n in gts:
            g = gts[n]
            gm = g['state'] == 'MISSION'
            ah.plot(gt_tau(g, d)[gm], g['gt_h'][gm], color=TEXT, lw=0.9, alpha=0.6, label='truth')
        ah.set_ylabel(f'{n}\nh (m)', fontsize=8)
        style(ah)
        if i == 0:
            ah.legend(loc='upper right', ncol=3, fontsize=7, frameon=False, labelcolor=TEXT)
        if i < len(names) - 1:
            ah.tick_params(labelbottom=False)
        else:
            ah.set_xlabel('mission time τ (s)')
    top.set_xlabel('camera y (m)')
    top.set_ylabel('camera x (m)')
    top.set_aspect('equal', adjustable='datalim')
    top.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=2, fontsize=8, frameon=False, labelcolor=TEXT)
    style(top)
    top.set_title('top view (dashed = plan)', color=TEXT2, fontsize=9, loc='left')
    fig.suptitle(f'{title}: planned vs flown trajectory', color=TEXT, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'trajectory.png'), dpi=130, facecolor='white')
    plt.close(fig)
    print('wrote', out)


def compare(sim_dir, real_dir, steady, out, title='4-drone line along y, hover'):
    S, R = load(sim_dir), load(real_dir)
    names = sorted(set(S[0]) & set(R[0]))
    mets = [('xy_rms_cm', 'x/y error RMS (cm)'), ('h_rms_cm', 'height error RMS (cm)'),
            ('traj_err_rms_cm', 'trajectory error RMS (cm)'), ('stick_dev_rms_rc', 'stick activity RMS (RC)')]
    ms = {n: metrics.drone_metrics(S[0][n], steady) for n in names}
    mr = {n: metrics.drone_metrics(R[0][n], steady) for n in names}
    fig, axs = plt.subplots(1, len(mets), figsize=(13, 3.6))
    x = np.arange(len(names))
    w = 0.38
    for a, (k, lab) in zip(axs, mets):
        vs = [ms[n][k] for n in names]
        vr = [mr[n][k] for n in names]
        a.bar(x - w / 2 - 0.01, vs, w, color=SERIES[0], label='simulation', edgecolor='white', linewidth=1)
        a.bar(x + w / 2 + 0.01, vr, w, color=SERIES[1], label='real drones', edgecolor='white', linewidth=1)
        a.set_xticks(x)
        a.set_xticklabels(names, fontsize=8)
        a.set_title(lab, color=TEXT, fontsize=9, loc='left')
        style(a)
    axs[0].legend(loc='upper left', fontsize=8, frameon=False, labelcolor=TEXT)
    fig.suptitle('Sim vs real, same firmware and parameters: %s, τ %g–%g s' % ((title,) + steady),
                 color=TEXT, fontsize=11, x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(out, dpi=130, facecolor='white')
    plt.close(fig)
    print('wrote', out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['flight', 'compare'])
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--title', default=None)
    ap.add_argument('--steady', default='2:15')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    if a.mode == 'flight':
        flight(a.dirs[0], a.title or os.path.basename(os.path.normpath(a.dirs[0])))
    else:
        compare(a.dirs[0], a.dirs[1], tuple(float(v) for v in a.steady.split(':')),
                a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sim_vs_real_hover_line.png'),
                a.title or '4-drone line along y, hover')


if __name__ == '__main__':
    main()
