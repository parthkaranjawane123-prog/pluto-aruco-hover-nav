#!/usr/bin/env python3
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, '..', '..', 'logs', 'sim2real'))
sys.path.insert(0, HERE)
FLIGHTS = [
    ('SIM 4-drone line wave', 'logs/final_line_wave', '0:40', 'sim'),
    ('SIM 4-drone circle wave', 'logs/final_circle4', '0:31.4', 'sim'),
    ('SIM hover line (4 drones)', 'logs/hover_line', '2:15', 'sim'),
    ('SIM line + traveling Z wave along y (4 drones)', 'logs/line_wave', '0:1e9', 'sim'),
    ('SIM circle r 0.5 m + Z wave (4 drones)', 'logs/circle_wave', '0:1e9', 'sim'),
    ('REAL circle r 0.5 m + Z wave 23 Nov 04:41 (drone4 alone)', 'real_logs/circle_drone4_0441', '0:1e9', 'real'),
    ('SIM line wave + injected pose blackouts', 'logs/line_wave_faults', '0:1e9', 'sim'),
    ('SIM hover line, BEFORE camera fix (old 1280x720 camera at 4 m)', 'logs/hover_line_oldcam', '2:15', 'sim'),
    ('SIM hover line, phone camera but no scale calibration', 'logs/hover_line_phonecam_nocal', '2:15', 'sim'),
]
COLS = [('xy_rms_cm', 'x/y RMS cm'), ('h_rms_cm', 'h RMS cm'), ('traj_err_rms_cm', 'traj err RMS cm'),
        ('traj_err_max_cm', 'traj err max cm'), ('true_traj_err_rms_cm', 'TRUE traj err RMS cm'),
        ('loc_xy_rms_cm', 'loc x/y RMS cm'), ('loc_h_rms_cm', 'loc h RMS cm'), ('wave_amp_ratio', 'wave amp ratio'),
        ('wave_lag_ms', 'wave lag ms'), ('pose_age_p50_ms', 'pose age p50 ms'), ('throttle_at_ceiling_pct', 'thr @1900 %'),
        ('worst_drop_cm', 'worst drop cm'), ('stick_dev_rms_rc', 'stick RMS RC'), ('interruptions_gt250ms', 'pose gaps >250ms')]


def fmt(v):
    if v is None:
        return '–'
    if isinstance(v, float):
        return '–' if v != v else f'{v:.2f}'
    return str(v)


def main():
    os.makedirs(os.path.join(LOGS, 'results'), exist_ok=True)
    allres, md = [], []
    for label, d, steady, kind in FLIGHTS:
        p = os.path.join(LOGS, d)
        if not os.path.isdir(p):
            continue
        out = subprocess.run([sys.executable, os.path.join(HERE, 'metrics.py'), p, '--label', label, '--steady', steady],
                             capture_output=True, text=True)
        if out.returncode:
            print(label, out.stderr[-300:])
            continue
        r = json.loads(out.stdout)
        allres.append(r)
        subprocess.run([sys.executable, os.path.join(HERE, 'plot_errors.py'), 'flight', p, '--title', label])
        md.append(f'\n### {label}\n\n`{d}`, window tau {steady} s\n')
        md.append('| drone | ' + ' | '.join(c[1] for c in COLS) + ' | faults | landed |')
        md.append('|' + '---|' * (len(COLS) + 3))
        for n, m in r['drones'].items():
            md.append(f'| {n} | ' + ' | '.join(fmt(m.get(k)) for k, _ in COLS) +
                      f" | {', '.join(m['faults']) or '–'} | {'yes' if m['completed_landing'] else 'no'} |")
        if r['swarm']:
            md.append('\nswarm: ' + ', '.join(f'{k} {fmt(v)}' for k, v in r['swarm'].items()))
    json.dump(allres, open(os.path.join(LOGS, 'results', 'metrics_all.json'), 'w'), indent=1)
    open(os.path.join(LOGS, 'results', 'metrics_table.md'), 'w').write('\n'.join(md) + '\n')
    for sim, real, steady, out, title in (
            ('logs/hover_line', 'real_logs/line_hover_0633', '2:15', 'sim_vs_real_hover_line.png', '4-drone hover line (23 Nov 06:33)'),
            ('logs/final_line_wave', 'real_logs/line_wave_0134', '0:40', 'sim_vs_real_line_wave.png', '4-drone line wave (27 Nov 01:34)'),
            ('logs/final_circle4', 'real_logs/circle4_0303', '0:31.4', 'sim_vs_real_circle4.png', '4-drone circle wave (27 Nov 03:03)')):
        subprocess.run([sys.executable, os.path.join(HERE, 'plot_errors.py'), 'compare', os.path.join(LOGS, sim),
                        os.path.join(LOGS, real), '--steady', steady, '--title', title,
                        '--out', os.path.join(LOGS, 'results', out)])
    print('\n'.join(md))


if __name__ == '__main__':
    main()
