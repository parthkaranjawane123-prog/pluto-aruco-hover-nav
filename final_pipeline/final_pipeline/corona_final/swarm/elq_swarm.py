#!/usr/bin/env python3
import argparse
import json
import math
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'control'))
import elq_mission as mission
import sep_guard

CAM_X_LIM = lambda h: 0.368 * (3.06 - h) - 0.032 - 0.05
CAM_Y_LIM = 0.55


def plan(a, names):
    n = len(names)
    if a.formation == 'circle':
        mis = mission.circle(n, centre=(a.cx, a.cy), radius=a.radius, height=a.height, speed=a.speed, laps=a.laps,
                             amp=a.amp, freq=a.freq, slot0=math.radians(a.slot0), t_move=a.t_move,
                             ramp_v=a.ramp_v, ramp_w=a.ramp_w, wave_k=float(a.waves_per_lap) if a.waves_per_lap else None)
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
    sep_guard.add_args(ap)
    ap.add_argument('--min-v', type=float, default=0.0, help='unused: battery checked by hand (kept for old command lines)')
    ap.add_argument('--max-rtt', type=float, default=150.0, help='refuse to fly if a link\'s min round trip is above this, ms')
    ap.add_argument('--thr-cap', type=float, default=1900.0, help='z_thr_max of the drones (thrust guard)')
    ap.add_argument('--takeoff-order', default=None, help='with --stagger: comma list, default the slot order')
    ap.add_argument('--stagger', action='store_true', help='take off one by one (each after the previous one holds)')
    ap.add_argument('--yaw-mode', type=int, default=0, help='mission heading reference: 0 hold, 1 sine sweep, 2 steps')
    ap.add_argument('--yaw-amp', type=float, default=0.0, help='deg')
    ap.add_argument('--yaw-period', type=float, default=10.0, help='s')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--cam-x-lim', type=float, default=None, help='take-off spot |x| limit, m (default: the D455 view at the flight height)')
    ap.add_argument('--cam-y-lim', type=float, default=CAM_Y_LIM, help='take-off spot |y| limit, m (default: the D455 view; 24 Nov: phone camera wider)')
    ap.add_argument('--keep-others', action='store_true', help='a drone that does not reach HOLD lands alone; the others fly on '
                    '(default: any drone failing lands all)')
    ap.add_argument('--pre-hold', type=float, default=0.0, help='seconds to hover in place after take-off before the mission')
    ap.add_argument('--force', action='store_true', help='fly despite plan warnings')
    ap.add_argument('--waves-per-lap', type=int, default=0, help='circle: K waves fixed in space around the circle: '
                    'freq = K * speed / (2 pi r), wave phase = K * slot angle -> every drone flies the same 3D path (27 Nov). '
                    '0 = derive shared-path phase from --freq and orbit speed')
    ap.add_argument('--ramp-v', type=float, default=0.0, help='circle speed ramp in/out, s (0 = full speed from T0; the move '
                    'to the slot then arrives at full speed)')
    ap.add_argument('--ramp-w', type=float, default=0.0, help='wave amplitude fade in/out, s (0 = full amplitude from T0)')
    ap.add_argument('--land-one-by-one', action='store_true', help='at the end, land the drones one at a time in drone '
                    'order; the others hold until the previous one is down (27 Nov)')
    ap.add_argument('--fixed-slots', action='store_true', help='circle: keep the slots at --slot0 + k * 360/n exactly; only '
                    'choose which drone takes which slot (default: also rotate the circle up to 15 deg for shorter moves)')
    ap.add_argument('--nearest-slot', action='store_true', help='circle with ONE drone: start from the point on the circle '
                    'nearest the drone (15 deg steps) instead of --slot0 (27 Nov)')
    ap.add_argument('--own-spots', action='store_true', help='hover with several drones: each holds over its own take-off spot, '
                    'one shared start time and landing for all (27 Nov; default: hover with several drones flies a line)')
    a = ap.parse_args()
    if a.waves_per_lap:
        a.freq = a.waves_per_lap * a.speed / (2 * math.pi * a.radius)
    names = a.drones.split(',')
    hover_here = a.formation == 'hover' and a.cx is None and len(names) == 1
    own_spots = a.formation == 'hover' and a.own_spots and len(names) > 1
    if a.own_spots and not own_spots:
        sys.exit('--own-spots needs --formation hover and more than one drone')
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
    if own_spots:
        print('  own spots: the plan above is replaced by each drone\'s take-off spot (checked after clock sync)')
    if a.dry_run:
        return
    if problems and not a.force and not own_spots:
        sys.exit('refusing to fly (fix the plan or pass --force)')

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node('elq_swarm')
    status = {}
    for nm in names:
        node.create_subscription(String, f'/{nm}/elq/status', lambda m, nm=nm: status.__setitem__(nm, json.loads(m.data)), 10)
    pub_cmd = {nm: node.create_publisher(String, f'/{nm}/elq/cmd', 10) for nm in names}
    pub_par = {nm: node.create_publisher(String, f'/{nm}/elq/params', 10) for nm in names}
    stop = {'n': 0}

    def on_int(sig, frm):
        stop['n'] += 1
        for nm in names:
            pub_cmd[nm].publish(String(data='kill' if stop['n'] >= 2 else 'land'))
        print('Ctrl-C: ' + ('KILL (motors off)' if stop['n'] >= 2 else 'LAND all (Ctrl-C again = motors off)'), flush=True)
    signal.signal(signal.SIGINT, on_int)

    def spin(sec):
        t = time.time()
        while time.time() - t < sec:
            rclpy.spin_once(node, timeout_sec=0.05)
            thrust_guard()

    def cmd_all(c):
        for nm in names:
            pub_cmd[nm].publish(String(data=c))
        spin(0.2)

    def wait(pred, timeout, what, through_stop=False):
        t = time.time()
        while time.time() - t < timeout and (through_stop or not stop['n']):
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
            t = time.time()
            if not low:
                weak.pop(nm, None)
            elif t - weak.setdefault(nm, t) > 2.0:
                pub_cmd[nm].publish(String(data='land'))
                print(f'{nm}: throttle at its ceiling and {s["ref"][2] - s["est"][2]:.2f} m below the reference for 2 s -> LAND (battery / thrust)', flush=True)
                weak[nm] = t + 1e9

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
    if own_spots:
        mis, problems = [], []
        for nm in names:
            a1 = argparse.Namespace(**vars(a))
            a1.cx, a1.cy = status[nm]['est'][0], status[nm]['est'][1]
            m1, _, _ = plan(a1, [nm])
            mis += m1
            print(f'  {nm}: hover over its spot ({a1.cx:+.2f}, {a1.cy:+.2f})', flush=True)
        sep = min(math.hypot(status[p]['est'][0] - status[q]['est'][0], status[p]['est'][1] - status[q]['est'][1])
                  for i, p in enumerate(names) for q in names[i + 1:])
        print(f'own spots: closest pair {sep:.2f} m apart; one start time and one landing for all', flush=True)
        if sep < a.min_sep:
            problems.append(f'two drones only {sep:.2f} m apart (< --min-sep {a.min_sep} m)')
        if problems and not a.force:
            sys.exit('refusing to fly: ' + '; '.join(problems))
        elif problems:
            print('WARNING (--force): ' + '; '.join(problems), flush=True)
    out = [f'{nm} at ({status[nm]["est"][0]:+.2f}, {status[nm]["est"][1]:+.2f})' for nm in names
           if abs(status[nm]['est'][0]) > (a.cam_x_lim or CAM_X_LIM(a.height)) or abs(status[nm]['est'][1]) > a.cam_y_lim]
    if out:
        sys.exit(f'refusing to fly: take-off spot outside the camera view at {a.height:.1f} m (|x| <= {(a.cam_x_lim or CAM_X_LIM(a.height)):.2f}, '
                 f'|y| <= {a.cam_y_lim:.2f}): ' + ', '.join(out) + ' - move it towards the centre')
    if (len(names) > 1 and a.formation in ('circle', 'line')) or (a.nearest_slot and len(names) == 1 and a.formation == 'circle'):
        starts = [status[nm]['est'][:2] for nm in names]
        if a.formation == 'circle' and a.fixed_slots:
            cands = [mis]
        elif a.formation == 'circle':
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
    for nm, m in zip(names, mis):
        vals = dict(m)
        vals['to_h'] = min(a.height, 1.0)
        if a.yaw_mode:
            vals.update(m_yaw_mode=float(a.yaw_mode), m_yaw_amp=math.radians(a.yaw_amp), m_yaw_period=float(a.yaw_period))
        pub_par[nm].publish(String(data=json.dumps(vals)))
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
    if a.stagger:
        ok = True
        order = a.takeoff_order.split(',') if a.takeoff_order else names
        assert sorted(order) == sorted(names), '--takeoff-order must list the same drones'
        for nm in order:
            pub_cmd[nm].publish(String(data='takeoff'))
            spin(0.2)
            print(f'{nm}: take-off', flush=True)
            t = time.time()
            while time.time() - t < 30 and not stop['n'] and status.get(nm, {}).get('state') != 'HOLD':
                spin(0.1)
            if status.get(nm, {}).get('state') != 'HOLD':
                if a.keep_others:
                    print(f'{nm} not holding after its take-off ({status.get(nm, {}).get("state")}) -> land {nm} only (--keep-others)', flush=True)
                    pub_cmd[nm].publish(String(data='land'))
                    continue
                print(f'{nm} not holding after its take-off ({status.get(nm, {}).get("state")}) -> land all', flush=True)
                ok = False
                break
            print(f'{nm}: holding at {status[nm]["est"][2]:.2f} m', flush=True)
        ok = ok and wait(lambda s: s['state'] == 'HOLD', 5, 'every drone holding')
    else:
        cmd_all('takeoff')
        ok = wait(lambda s: s['state'] == 'HOLD', 30, 'every drone holding')
    if a.keep_others and not stop['n']:
        held = [nm for nm in names if status.get(nm, {}).get('state') == 'HOLD']
        for nm in names:
            if nm not in held:
                pub_cmd[nm].publish(String(data='land'))
                print(f'{nm} not holding ({status.get(nm, {}).get("state")}) -> land {nm} only, the others continue', flush=True)
        if held:
            names[:] = held
            ok = True
    if not ok or stop['n']:
        cmd_all('land'); wait(lambda s: s['state'] in ('LANDED', 'OFF', 'KILLED'), 30, 'landed', through_stop=True); spin(1); return
    if a.pre_hold > 0:
        print(f'hovering {a.pre_hold:.0f} s before the mission', flush=True)
        t = time.time()
        while time.time() - t < a.pre_hold and not stop['n']:
            spin(0.1)
    for _ in range(int(2 / 0.5)):
        report(); spin(0.5)
    planned_sep = sep_guard.planned_closest(mission, mis, locals().get('tsep'))
    pub_sp = {nm: node.create_publisher(String, f'/{nm}/elq/setpoint', 10) for nm in names}
    flight = None
    if a.sep_guard == 'on' and len(names) > 1:
        flight = sep_guard.fly_streamed(a, names, mis, planned_sep, status, spin, pub_cmd, pub_sp, lambda d: String(data=d),
                                        stop, report=report, log=lambda s: print(s, flush=True))
    else:
        print('inter-drone distance failsafe OFF: onboard mission, distances only logged', flush=True)
        T0 = time.time() + a.t_move + 2.0
        cmd_all(f'start {T0:.6f}')
        spin(0.6)
        echo = {nm: status[nm].get('t0_echo') for nm in names}
        want = int(T0 * 1e6) & 0xffffffff
        if any(e is None or abs(((e - want + 2 ** 31) % 2 ** 32) - 2 ** 31) > 1000 for e in echo.values()):
            print('start time not echoed by every drone:', echo, '-> HOLD all', flush=True)
            cmd_all('hold')
        t_end = T0 + mission.t_end(mis[0]) + 2.0
        comm = sep_guard.CommWatch(names, a.comm_timeout, log=lambda s: print(s, flush=True))
        min_d = [9.0, None]
        while time.time() < t_end and not stop['n']:
            report()
            for _ in range(10):
                spin(0.1)
                for nm in comm.update(time.time(), status, {nm for nm in names if status[nm]['state'] in ('MISSION', 'HOLD')}):
                    for _ in range(3):
                        pub_cmd[nm].publish(String(data='land'))
                air = [nm for nm in names if status[nm]['state'] in ('MISSION', 'HOLD', 'LAND', 'STREAM')]
                for p_, q_ in ((p_, q_) for k, p_ in enumerate(air) for q_ in air[k + 1:]):
                    d = math.dist(status[p_]['est'][:3], status[q_]['est'][:3])
                    if d < min_d[0]:
                        min_d[:] = [d, (p_, q_)]
            left = [nm for nm in names if status[nm]['state'] in ('LAND', 'LANDED', 'KILLED', 'OFF')]
            if left:
                print(f'left the mission: {left} (faults {[status[nm]["fault"] for nm in left]}) - the others continue', flush=True)
            if len(left) == len(names):
                break
        if min_d[1]:
            print(f'SEP_GUARD summary: off, min distance {min_d[0]:.3f} m ({"-".join(min_d[1])}) (every airborne drone)', flush=True)
    if not stop['n'] and a.land_one_by_one and len(names) > 1:
        for nm in names:
            if stop['n']:
                break
            if status.get(nm, {}).get('state') in ('LANDED', 'OFF', 'KILLED'):
                continue
            pub_cmd[nm].publish(String(data='land'))
            print(f'{nm}: land (one at a time)', flush=True)
            t = time.time()
            while time.time() - t < 20 and not stop['n'] and status.get(nm, {}).get('state') not in ('LANDED', 'OFF', 'KILLED'):
                spin(0.1)
            print(f'{nm}: {status.get(nm, {}).get("state")}', flush=True)
        if stop['n']:
            cmd_all('land')
    elif not stop['n']:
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
