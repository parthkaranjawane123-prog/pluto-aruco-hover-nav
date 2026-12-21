#!/usr/bin/env python3
import json
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

SPOTS = {'drone1': (0.17, -0.06), 'drone2': (0.68, -0.07), 'drone3': (-0.22, -0.05), 'drone4': (-0.79, -0.06)}
import os
if os.environ.get('FAKE_SPOTS'):
    SPOTS = {k: tuple(v) for k, v in json.loads(os.environ['FAKE_SPOTS']).items()}
LIFT_DELAY = {'drone1': 4.0, 'drone2': 1.0, 'drone3': 1.0, 'drone4': 0.8}

rclpy.init()
node = Node('fake_links')
D = {}
for nm, (x, y) in SPOTS.items():
    D[nm] = dict(state='OFF', est=[x, y, 0.0], t_take=None, t0=None, mis={}, log=[], t_land=None)


def on_cmd(nm, m):
    d, c, now = D[nm], m.data, time.time()
    d['log'].append((now, c))
    if c == 'enable' and d['state'] == 'OFF':
        d['state'] = 'IDLE'
    elif c == 'takeoff':
        d['state'], d['t_take'] = 'RAMP', now
    elif c.startswith('start '):
        d['t0'] = float(c.split()[1])
    elif c == 'land' and d['state'] not in ('LANDED', 'OFF'):
        d['state'], d['t_land'] = 'LAND', now


def on_par(nm, m):
    D[nm]['mis'].update(json.loads(m.data))


pubs = {}
for nm in SPOTS:
    node.create_subscription(String, f'/{nm}/elq/cmd', lambda m, nm=nm: on_cmd(nm, m), 10)
    node.create_subscription(String, f'/{nm}/elq/params', lambda m, nm=nm: on_par(nm, m), 10)
    pubs[nm] = node.create_publisher(String, f'/{nm}/elq/status', 10)

ARGS = sys.argv[1:] or ['--formation', 'hover', '--own-spots', '--height', '1.0', '--hold', '6', '--cam-x-lim', '1.5',
                        '--cam-y-lim', '1.0', '--min-sep', '0.35']
OWN = '--own-spots' in ARGS
runner = subprocess.Popen([sys.executable, '-u', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'swarm', 'elq_swarm.py'), ','.join(SPOTS)] + ARGS,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
t_start = time.time()
while runner.poll() is None and time.time() - t_start < 110:
    now = time.time()
    for nm, d in D.items():
        if d['state'] == 'RAMP' and now - d['t_take'] > LIFT_DELAY[nm]:
            d['state'] = 'HOLD'; d['est'][2] = 1.0
        if d['state'] == 'HOLD' and d['t0'] and now >= d['t0']:
            d['state'] = 'MISSION'; d['t_mis'] = now
        if d['state'] == 'LAND' and now - d['t_land'] > 2.0:
            d['state'] = 'LANDED'; d['est'][2] = 0.0
        s = dict(state=d['state'], flags=0x2 | 0x4 | 0x80, est=list(d['est']), ref=list(d['est']), rc=[1500, 1500, 1600, 1500],
                 pose_age=0.1, rtt_ms=45.0, vbat=4.1, fault=0, params_ok=bool(d['mis']),
                 t0_echo=(int(d['t0'] * 1e6) & 0xffffffff) if d['t0'] else None)
        pubs[nm].publish(String(data=json.dumps(s)))
    rclpy.spin_once(node, timeout_sec=0.05)
out = runner.communicate()[0] if runner.poll() is not None else '(runner still running: killed)'
if runner.poll() is None:
    runner.kill()
print(out)
print('--- fake-link verdict ---')
t0s = {nm: d['t0'] for nm, d in D.items()}
lands = {nm: d['t_land'] for nm, d in D.items()}
ok = True
for nm, d in D.items():
    cx, cy = d['mis'].get('m_cx'), d['mis'].get('m_cy')
    sx, sy = SPOTS[nm]
    spot_ok = (cx is not None and abs(cx - sx) < 1e-6 and abs(cy - sy) < 1e-6) if OWN else cx is not None
    ok &= spot_ok and d['t0'] is not None and d['t_land'] is not None
    print(f"{nm}: mission centre ({cx}, {cy}) own spot {'OK' if spot_ok else 'WRONG'}; slot {d['mis'].get('m_slot')}; "
          f"T0 {t0s[nm]}; land command at {('%.2f s' % (lands[nm] - t_start)) if lands[nm] else None}")
if ok:
    same_t0 = len(set(t0s.values())) == 1
    land_spread = max(lands.values()) - min(lands.values())
    print(f"one shared T0: {same_t0}; landing commands spread {land_spread * 1000:.0f} ms")
    ok = same_t0 and land_spread < 0.5
print('PASS' if ok else 'FAIL')
