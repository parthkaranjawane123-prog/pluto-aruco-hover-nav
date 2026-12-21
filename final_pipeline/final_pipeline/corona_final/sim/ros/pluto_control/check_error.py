#!/usr/bin/env python3
import math
import statistics
import sys
import time

import rclpy
from nav_msgs.msg import Odometry

from drona.msg import ControlState

SETTLE_S = 3.0
BANDS_CM = (1.0, 2.0, 5.0)


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else 30.0
    rclpy.init()
    node = rclpy.create_node('check_error')
    err = {'x': [], 'y': [], 'h': []}
    truth = {'x': [], 'y': [], 'z': []}
    st = {'tgt': None, 'tgt_t': 0.0, 'collecting': False}

    def on_state(m):
        now = time.monotonic()
        tgt = (m.tgt_x_m, m.tgt_y_m, m.tgt_h_m)
        if st['tgt'] is None or any(abs(a - b) > 1e-4 for a, b in zip(tgt, st['tgt'])):
            st['tgt'], st['tgt_t'] = tgt, now
        ok = m.state == ControlState.FLYING and now - st['tgt_t'] > SETTLE_S and not math.isnan(m.err_x_cm)
        st['collecting'] = ok
        if ok:
            err['x'].append(m.err_x_cm)
            err['y'].append(m.err_y_cm)
            err['h'].append(m.err_h_cm)

    def on_odom(m):
        if st['collecting']:
            p = m.pose.pose.position
            truth['x'].append(p.x * 100)
            truth['y'].append(p.y * 100)
            truth['z'].append(p.z * 100)

    node.create_subscription(ControlState, 'drone/control_state', on_state, 50)
    node.create_subscription(Odometry, 'pluto/odometry', on_odom, 50)
    print(f'Collecting {duration:.0f} s of steady FLYING (setpoint reached) ...')
    t_end, last_print = None, 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            n = len(err['x'])
            if n and t_end is None:
                t_end = time.monotonic() + duration
            if t_end is None and time.monotonic() - last_print > 5.0:
                print('  waiting: drone must be FLYING with the setpoint reached')
                last_print = time.monotonic()
            if t_end is not None and time.monotonic() >= t_end:
                break
    except KeyboardInterrupt:
        pass

    n = len(err['x'])
    if n < 10:
        print('Not enough samples.')
        return
    print(f'\n{n} samples ({n / 40.0:.0f} s at 40 Hz). Error = target - estimate, in cm:')
    print('axis   mean|e|   RMS    max|e|   ' + '   '.join(f'<={b:g}cm' for b in BANDS_CM))
    for a in ('x', 'y', 'h'):
        e = err[a]
        mean_abs = sum(abs(v) for v in e) / n
        rms = math.sqrt(sum(v * v for v in e) / n)
        within = [100.0 * sum(abs(v) <= b for v in e) / n for b in BANDS_CM]
        print(f'{a:>4}   {mean_abs:6.2f}  {rms:6.2f}  {max(abs(v) for v in e):6.2f}   ' +
              '   '.join(f'{w:5.0f}%' for w in within))
    if len(truth['x']) > 10:
        print('\nTRUE position (simulator /pluto/odometry), wobble around its mean, cm:')
        for a in ('x', 'y', 'z'):
            v = truth[a]
            print(f'{a:>4}   std {statistics.pstdev(v):5.2f}   peak-peak {max(v) - min(v):5.2f}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
