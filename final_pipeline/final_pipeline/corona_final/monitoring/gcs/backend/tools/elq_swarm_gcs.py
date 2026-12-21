#!/usr/bin/env python3
import argparse
import json
import math
import os
import signal
import sys
import time

HERE = os.path.expanduser(os.environ.get('ELQ_HOST', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'swarm')))
sys.path.insert(0, HERE)
import elq_mission as mission
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'swarm'))
import sep_guard
import simclock

CAM_X_LIM = lambda h: 0.368 * (3.06 - h) - 0.032 - 0.05
CAM_Y_LIM = 0.55


def plan(a, names):
    n = len(names)
    if a.formation == 'circle':
        mis = mission.circle(n, centre=(a.cx, a.cy), radius=a.radius, height=a.height, speed=a.speed, laps=a.laps,
                             amp=a.amp, freq=a.freq, slot0=math.radians(a.slot0), t_move=a.t_move,
                             wave_k=2 * math.pi * a.freq * a.radius / a.speed, ramp_v=0.0, ramp_w=0.0)
    elif a.formation == 'line':
        mis = mission.line(n, centre=(a.cx, a.cy), spacing=a.spacing, psi=math.radians(a.psi), height=a.height,
                           duration=a.duration, amp=a.amp, freq=a.freq, lat_amp=a.lat_amp, t_move=a.t_move)
    else:
        mis = mission.line(n, centre=(a.cx, a.cy), spacing=a.spacing, psi=math.radians(a.psi), height=a.height, duration=a.hold,
                           amp=0.0, t_move=a.t_move)
    for i, m in enumerate(mis):
        m['m_id'] = 0
    problems = []
    sep = mission.min_separation(mis) if n > 1 else 9.0
    if sep < a.min_sep:
        problems.append(f'closest approach {sep:.2f} m < {a.min_sep} m')
    for nm, m in zip(names, mis):
        T = mission.t_end(m)
        for k in range(41):
            p = mission.evaluate(m, T * k / 40.0)[0]
            if abs(p[0]) > (a.cam_x_lim or CAM_X_LIM(p[2])) + 1e-3 or abs(p[1]) > (a.cam_y_lim or CAM_Y_LIM) + 1e-3:
                problems.append(f'{nm} leaves the camera view at ({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:.2f})')
                break
    return mis, sep, problems


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('drones')
    ap.add_argument('--formation', default='circle', choices=['circle', 'line', 'hover'])
    ap.add_argument('--cx', type=float, default=None, help='default: 0 (circle/line); hover: where the drone is')
    ap.add_argument('--cy', type=float, default=None)
    ap.add_argument('--radius', type=float, default=0.5)
    ap.add_argument('--height', type=float, default=1.0)
    ap.add_argument('--speed', type=float, default=0.08)
    ap.add_argument('--laps', type=float, default=1.0)
    ap.add_argument('--amp', type=float, default=0.12)
    ap.add_argument('--freq', type=float, default=0.14)
    ap.add_argument('--slot0', type=float, default=0.0, help='deg')
    ap.add_argument('--spacing', type=float, default=0.6)
    ap.add_argument('--psi', type=float, default=0.0, help='line direction, deg')
    ap.add_argument('--duration', type=float, default=40.0)
    ap.add_argument('--lat-amp', type=float, default=0.0)
    ap.add_argument('--hold', type=float, default=20.0)
    ap.add_argument('--t-move', type=float, default=6.0)
    ap.add_argument('--min-sep', type=float, default=0.5)
    ap.add_argument('--cam-x-lim', type=float, default=None, help='|x| limit of every planned point and take-off spot, m '
                    '(GCS: its arena minus the edge margin; default: the camera model at the flight height)')
    ap.add_argument('--cam-y-lim', type=float, default=None, help='|y| limit, m (GCS: its arena; default the camera model)')
    sep_guard.add_args(ap)
    ap.add_argument('--min-v', type=float, default=0.0, help='unused: battery checked by hand (kept for old command lines)')
    ap.add_argument('--max-rtt', type=float, default=150.0, help='refuse to fly if a link\'s min round trip is above this, ms')
    ap.add_argument('--thr-cap', type=float, default=1900.0, help='z_thr_max of the drones (thrust guard)')
    ap.add_argument('--land-cut', type=float, default=0.06, help='landing: motors off ( kill ) once a drone is within this '
                    'of its height on the floor at Start, m ( 0 = off: the firmware\'s own touchdown check only )')
    ap.add_argument('--takeoff-order', default=None, help='with --stagger: comma list, default the slot order')
    ap.add_argument('--stagger', action='store_true', help='take off one by one (each after the previous one holds)')
    ap.add_argument('--yaw-mode', type=int, default=0, help='mission heading reference: 0 hold, 1 sine sweep, 2 steps')
    ap.add_argument('--yaw-amp', type=float, default=0.0, help='deg')
    ap.add_argument('--yaw-period', type=float, default=10.0, help='s')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--force', action='store_true', help='fly despite plan warnings')
    a = ap.parse_args()
    names = a.drones.split(',')
    hover_here = a.formation == 'hover' and a.cx is None and len(names) == 1
    a.cx = 0.0 if a.cx is None else a.cx
    a.cy = 0.0 if a.cy is None else a.cy
    mis, sep, problems = plan(a, names)
    if hover_here:
        print('  hover: centred on the drone\'s position at start (not the plan above)')
    print(f'plan: {a.formation}, {len(names)} drones, closest approach {sep:.2f} m, mission {mission.t_end(mis[0]):.1f} s')
    for nm, m in zip(names, mis):
        p0 = mission.evaluate(m, 0)[0]
        print(f'  {nm}: slot start ({p0[0]:+.2f}, {p0[1]:+.2f}, {p0[2]:.2f}) m, wave phase {math.degrees(m["m_wphase"]):+.0f} deg')
    for p in problems:
        print('  PROBLEM:', p)
    if a.dry_run:
        return
    if problems and not a.force:
        sys.exit('refusing to fly (fix the plan or pass --force)')

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node('elq_swarm')
    simclock.attach(node)
    status = {}
    for nm in names:
        node.create_subscription(String, f'/{nm}/elq/status', lambda m, nm=nm: status.__setitem__(nm, json.loads(m.data)), 10)
    pub_cmd = {nm: node.create_publisher(String, f'/{nm}/elq/cmd', 10) for nm in names}
    pub_par = {nm: node.create_publisher(String, f'/{nm}/elq/params', 10) for nm in names}
    stop = {'n': 0}
    ctl = {'paused': False}
    node.create_subscription(String, '/swarm/gcs/ctl', lambda m: ctl.__setitem__(m.data.strip(), True), 10)

    def on_int(sig, frm):
        stop['n'] += 1
        for nm in names:
            pub_cmd[nm].publish(String(data='kill' if stop['n'] >= 2 else 'land'))
        print('Ctrl-C: ' + ('KILL (motors off)' if stop['n'] >= 2 else 'LAND all (Ctrl-C again = motors off)'), flush=True)
    signal.signal(signal.SIGINT, on_int)

    def timer(t0, t1):
        print(f'GCS_TIMER {simclock.to_wall(t0):.3f} {simclock.to_wall(t1):.3f}', flush=True)
        if simclock.ON:
            print(f'GCS_TIMER_SIM {t0:.3f} {t1:.3f}', flush=True)

    def spin(sec):
        t = simclock.now()
        while simclock.now() - t < sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            thrust_guard()
            land_cutoff()

    def cmd_all(c):
        for nm in names:
            pub_cmd[nm].publish(String(data=c))
        spin(0.2)

    def wait(pred, timeout, what, through_stop=False):
        t = simclock.now()
        while simclock.now() - t < timeout and (through_stop or not stop['n']):
            spin(0.1)
            if all(nm in status and pred(status[nm]) for nm in names):
                return True
        bad = [(nm, status.get(nm, {}).get('state')) for nm in names if not (nm in status and pred(status[nm]))]
        print(f'TIMEOUT waiting for {what}: {bad}', flush=True)
        return False

    weak = {}

    def thrust_guard():
        for nm in names:
            s = status.get(nm)
            if not s or s['state'] not in ('CLIMB', 'HOLD', 'MISSION', 'STREAM'):
                weak.pop(nm, None)
                continue
            low = s['rc'][2] >= a.thr_cap - 2 and s['est'][2] < s['ref'][2] - 0.25
            t = simclock.now()
            if not low:
                weak.pop(nm, None)
            elif t - weak.setdefault(nm, t) > 2.0:
                pub_cmd[nm].publish(String(data='land'))
                print(f'{nm}: throttle at its ceiling and {s["ref"][2] - s["est"][2]:.2f} m below the reference for 2 s -> LAND (battery / thrust)', flush=True)
                weak[nm] = t + 1e9

    h0 = {}
    cut = set()

    def land_cutoff():
        if a.land_cut <= 0:
            return
        for nm, z0 in h0.items():
            s = status.get(nm)
            if nm in cut or not s or s['state'] != 'LAND' or s['est'][2] > z0 + a.land_cut:
                continue
            cut.add(nm)
            for _ in range(3):
                pub_cmd[nm].publish(String(data='kill'))
            print(f'{nm}: landing at {s["est"][2]:.3f} m, within {a.land_cut:.2f} m of its start height {z0:.3f} m -> '
                  f'CUTOFF (motors off)', flush=True)

    def report():
        line = []
        for nm in names:
            s = status.get(nm)
            if s:
                line.append(f"{nm} {s['state']} h {s['est'][2]:.2f} age {s['pose_age'] * 1000:.0f}ms rtt {s['rtt_ms']:.0f} "
                            f"V {s['vbat']:.2f} {'F%d' % s['fault'] if s['fault'] else ''}")
        print(time.strftime('%H:%M:%S'), ' | '.join(line), flush=True)

    spin(2.0)
    if not wait(lambda s: s['flags'] & 0x4 and s['flags'] & 0x2, 10, 'clock sync + fresh poses'):
        sys.exit(1)
    if hover_here:
        a.cx, a.cy = status[names[0]]['est'][0], status[names[0]]['est'][1]
        mis, sep, problems = plan(a, names)
        print(f'hover over the drone\'s spot ({a.cx:+.2f}, {a.cy:+.2f})', flush=True)
        if problems and not a.force:
            sys.exit('refusing to fly: ' + '; '.join(problems))
    out = [f'{nm} at ({status[nm]["est"][0]:+.2f}, {status[nm]["est"][1]:+.2f})' for nm in names
           if abs(status[nm]['est'][0]) > (a.cam_x_lim or CAM_X_LIM(a.height)) or abs(status[nm]['est'][1]) > (a.cam_y_lim or CAM_Y_LIM)]
    if out:
        sys.exit(f'refusing to fly: take-off spot outside the camera view at {a.height:.1f} m (|x| <= {a.cam_x_lim or CAM_X_LIM(a.height):.2f}, '
                 f'|y| <= {a.cam_y_lim or CAM_Y_LIM:.2f}): ' + ', '.join(out) + ' - move it towards the centre')
    cands = [mis]
    if len(names) > 1 and a.formation in ('circle', 'line'):
        starts = [status[nm]['est'][:2] for nm in names]
        if a.formation == 'circle':
            cands = []
            for k in range(24):
                a2 = argparse.Namespace(**vars(a)); a2.slot0 = a.slot0 + k * (360.0 / len(names)) / 24
                c, _, _ = plan(a2, names)
                cands.append(c)
        else:
            cands = [mis]
        mis, tsep, tmargin, tlen = mission.assign_slots(cands, starts, a.min_sep)
        sep = mission.min_separation(mis)
        print(f'slots: moves to the slots keep >= {tsep:.2f} m apart (no pair closer than min({a.min_sep}, its start gap) by '
              f'{-min(tmargin, 0):.2f} m; total path {tlen:.2f} m); closest approach on the formation {sep:.2f} m', flush=True)
        for nm, m, s0 in zip(names, mis, starts):
            p0 = mission.evaluate(m, 0)[0]
            print(f'  {nm}: from ({s0[0]:+.2f}, {s0[1]:+.2f}) to slot ({p0[0]:+.2f}, {p0[1]:+.2f}), wave phase {math.degrees(m["m_wphase"]):+.0f} deg', flush=True)
        bad = []
        if tmargin < -0.02:
            bad.append(f'the moves to the slots bring two drones {tsep:.2f} m close (closer than {a.min_sep} m and than they stood)')
        if sep < a.min_sep:
            bad.append(f'closest approach on the formation {sep:.2f} m (< {a.min_sep} m)')
        if bad:
            sys.exit('refusing to fly: ' + '; '.join(bad) + ' - move the drones on the floor nearer their slots')
    def upload(nm, m):
        vals = dict(m)
        vals['to_h'] = min(a.height, 1.0)
        if a.yaw_mode:
            vals.update(m_yaw_mode=float(a.yaw_mode), m_yaw_amp=math.radians(a.yaw_amp), m_yaw_period=float(a.yaw_period))
        pub_par[nm].publish(String(data=json.dumps(vals)))

    for nm, m in zip(names, mis):
        upload(nm, m)
    spin(1.0)
    if not wait(lambda s: s.get('params_ok') and s['flags'] & 0x80, 10, 'mission uploaded and checked'):
        sys.exit(1)
    slow = {nm: round(status[nm]['rtt_ms']) for nm in names if not (status[nm].get('rtt_ms') or 0) < a.max_rtt}
    if slow:
        sys.exit(f'refusing to fly: link round trip too slow {slow} ms (> {a.max_rtt:.0f}): restart the link and power-cycle the drone')
    v = {nm: status[nm]['vbat'] for nm in names}
    print('battery before:', {k: round(x, 2) for k, x in v.items()})
    cmd_all('enable')
    cmd_all('arm')
    if not wait(lambda s: s['state'] == 'IDLE', 8, 'IDLE (armed + enabled)'):
        cmd_all('disarm'); spin(1); sys.exit(1)
    samples = {nm: [] for nm in names}
    for _ in range(6):
        spin(0.1)
        for nm in names:
            samples[nm].append(status[nm]['est'][2])
    h0.update({nm: sum(v) / len(v) for nm, v in samples.items()})
    print('start height (floor):', {nm: round(z, 3) for nm, z in h0.items()},
          f'-> landing cutoff within {a.land_cut:.2f} m of it' if a.land_cut > 0 else '-> landing cutoff off', flush=True)
    if a.stagger:
        ok = True
        order = a.takeoff_order.split(',') if a.takeoff_order else names
        assert sorted(order) == sorted(names), '--takeoff-order must list the same drones'
        for nm in order:
            pub_cmd[nm].publish(String(data='takeoff'))
            spin(0.2)
            print(f'{nm}: take-off', flush=True)
            t = simclock.now()
            while simclock.now() - t < 30 and not stop['n'] and status.get(nm, {}).get('state') != 'HOLD':
                spin(0.1)
            if status.get(nm, {}).get('state') != 'HOLD':
                print(f'{nm} not holding after its take-off ({status.get(nm, {}).get("state")}) -> land all', flush=True)
                ok = False
                break
            print(f'{nm}: holding at {status[nm]["est"][2]:.2f} m', flush=True)
        ok = ok and wait(lambda s: s['state'] == 'HOLD', 5, 'every drone holding')
    else:
        cmd_all('takeoff')
        ok = wait(lambda s: s['state'] == 'HOLD', 30, 'every drone holding')
    if not ok or stop['n']:
        cmd_all('land'); wait(lambda s: s['state'] in ('LANDED', 'OFF', 'KILLED'), 30, 'landed', through_stop=True); spin(1); return
    for _ in range(int(2 / 0.5)):
        report(); spin(0.5)
    def resume_slots(fly):
        import numpy as np
        from scipy.optimize import linear_sum_assignment
        starts = [status[nm]['est'][:2] for nm in fly]
        S = np.asarray(starts, float)
        best = None
        for cand in cands:
            G = np.asarray([mission.evaluate(m, 0)[0][:2] for m in cand], float)
            C = ((S[:, None, :] - G[None, :, :]) ** 2).sum(-1)
            r, c = linear_sum_assignment(C)
            sep, margin = mission.transit_separation(starts, [G[k] for k in c], a.min_sep)
            key = (min(round(margin, 3), 0.0), -float(C[r, c].sum()))
            if best is None or key > best[0]:
                best = (key, [cand[k] for k in c], sep, margin, float(np.sqrt(C[r, c]).sum()))
        _, new, sep, margin, length = best
        print(f'resume slots: closest approach on the moves {sep:.2f} m, total path {length:.2f} m', flush=True)
        for nm, m, s0 in zip(fly, new, starts):
            p0 = mission.evaluate(m, 0)[0]
            print(f'  {nm}: from ({s0[0]:+.2f}, {s0[1]:+.2f}) to slot ({p0[0]:+.2f}, {p0[1]:+.2f})', flush=True)
        if margin < -0.02:
            print(f'resume: the moves would bring two drones {sep:.2f} m close (< {a.min_sep} m)', flush=True)
            return False
        for nm, m in zip(fly, new):
            upload(nm, m)
        spin(0.5)
        t = simclock.now()
        while simclock.now() - t < 8 and not stop['n']:
            spin(0.1)
            if all(status[nm].get('params_ok') and status[nm]['flags'] & 0x80 for nm in fly):
                return True
        print(f'resume: new slots not confirmed by {[nm for nm in fly if not status[nm].get("params_ok")]}', flush=True)
        return False

    planned_sep = sep_guard.planned_closest(mission, mis, locals().get('tsep')) if hasattr(mission, 'min_separation') else None
    pub_sp = {nm: node.create_publisher(String, f'/{nm}/elq/setpoint', 10) for nm in names}
    flight = None
    if a.sep_guard == 'on' and len(names) > 1:
        t_est = mission.t_end(mis[0]) + a.t_move + 4.0
        timer(simclock.now(), simclock.now() + t_est)
        flight = sep_guard.fly_streamed(a, names, mis, planned_sep, status, spin, pub_cmd, pub_sp, lambda d: String(data=d),
                                        stop, report=report, ctl=ctl, log=lambda s: print(s, flush=True))
    else:
        print('inter-drone distance failsafe OFF: onboard mission, distances only logged', flush=True)
        T0 = simclock.now() + a.t_move + 2.0
        cmd_all(f'start {T0:.6f}')
        spin(0.6)
        echo = {nm: status[nm].get('t0_echo') for nm in names}
        want = int(T0 * 1e6) & 0xffffffff
        if any(e is None or abs(((e - want + 2 ** 31) % 2 ** 32) - 2 ** 31) > 1000 for e in echo.values()):
            print('start time not echoed by every drone:', echo, '-> HOLD all', flush=True)
            cmd_all('hold')
        t_end = T0 + mission.t_end(mis[0]) + 2.0
        timer(T0, t_end)
        comm = sep_guard.CommWatch(names, a.comm_timeout, log=lambda s: print(s, flush=True))
        while (simclock.now() < t_end or ctl['paused']) and not stop['n']:
            report()
            for _ in range(10):
                spin(0.1)
                for nm in comm.update(simclock.now(), status, {nm for nm in names if status[nm]['state'] in ('MISSION', 'HOLD')}):
                    for _ in range(3):
                        pub_cmd[nm].publish(String(data='land'))
                if 'hold' in ctl or 'resume' in ctl and ctl['paused']:
                    break
            if ctl.pop('hold', False):
                ctl['paused'] = True
                cmd_all('hold')
                print('GCS: HOLD all (mission paused)', flush=True)
            if ctl.pop('resume', False) and ctl['paused']:
                fly = [nm for nm in names if status[nm]['state'] == 'HOLD']
                if fly and resume_slots(fly):
                    ctl['paused'] = False
                    T0 = simclock.now() + a.t_move + 2.0
                    cmd_all(f'start {T0:.6f}')
                    t_end = T0 + mission.t_end(mis[0]) + 2.0
                    timer(T0, t_end)
                    print(f'GCS: RESUME, mission restarts at T0 (move to slots {a.t_move:.0f} s)', flush=True)
                else:
                    print('GCS: RESUME refused, every drone keeps holding (see above)', flush=True)
            left = [nm for nm in names if status[nm]['state'] in ('LAND', 'LANDED', 'KILLED', 'OFF')]
            if left:
                print(f'left the mission: {left} (faults {[status[nm]["fault"] for nm in left]}) - the others continue', flush=True)
            if len(left) == len(names):
                break
    if not stop['n']:
        cmd_all('land')
    wait(lambda s: s['state'] in ('LANDED', 'OFF', 'KILLED'), 40, 'every drone landed', through_stop=True)
    if flight is not None:
        print(flight.summary(), flush=True)
    spin(1.0)
    print('battery after:', {nm: round(status[nm]['vbat'], 2) for nm in names})
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
