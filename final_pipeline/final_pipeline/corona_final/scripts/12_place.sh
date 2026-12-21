#!/bin/bash
source "$(dirname "$0")/env.sh"
R=${1:-0.5}; CX=${2:-0}; CY=${3:--0.06}
ELQ=$ELQ python3 - "$LOGS" "$R" "$CX" "$CY" $DRONES <<'PY'
import glob, os, sys, time, math
sys.path.insert(0, os.path.join(os.environ['ELQ'], 'swarm'))
import elq_mission as M
logs, R, CX, CY = sys.argv[1], *map(float, sys.argv[2:5]); names = [f'drone{n}' for n in sys.argv[5:]]
pos = {}
for nm in names:
    f = sorted(glob.glob(f'{logs}/*{nm}_elq.csv'), key=os.path.getmtime)[-1]
    last = open(f).read().strip().split('\n')[-1].split(',')
    age = time.time() - float(last[0])
    if age > 15: print(f'{nm}: NO STATUS for {age:.0f} s (drone off or link down)'); continue
    pos[nm] = (float(last[4]), float(last[5]))
slots = M.circle(4, centre=(CX, CY), radius=R)
print('slots (drone frame):', ', '.join(f'{d} deg ({CX + R * math.cos(math.radians(d)):+.2f}, {CY + R * math.sin(math.radians(d)):+.2f})' for d in (0, 90, 180, 270)))
if len(pos) == len(names):
    mis, tsep, tmargin, tlen = M.assign_slots([slots], [pos[n] for n in names], 0.45)
    for nm, m in zip(names, mis):
        p = M.evaluate(m, 0)[0]; d = math.dist(pos[nm], p[:2])
        print(f'{nm}: at ({pos[nm][0]:+.2f}, {pos[nm][1]:+.2f}) -> slot {math.degrees(m["m_slot"]) % 360:3.0f} deg ({p[0]:+.2f}, {p[1]:+.2f}), {d:.2f} m away')
    print(f'moves keep >= {tsep:.2f} m apart: ' + ('OK' if tmargin >= -0.02 else 'TOO CLOSE - move the drones nearer their slots'))
PY
