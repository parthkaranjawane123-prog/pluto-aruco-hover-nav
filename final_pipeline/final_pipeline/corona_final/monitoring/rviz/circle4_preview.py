#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'swarm'))
import elq_mission as M

ap = argparse.ArgumentParser()
ap.add_argument('--drones', default='drone1,drone2,drone3,drone4')
ap.add_argument('--radius', type=float, default=0.4)
ap.add_argument('--speed', type=float, default=0.08)
ap.add_argument('--laps', type=float, default=1.0)
ap.add_argument('--amp', type=float, default=0.12)
ap.add_argument('--freq', type=float, default=None, help='default: set by --waves-per-lap (wave fixed in space)')
ap.add_argument('--waves-per-lap', type=int, default=5, help='K waves around the circle: freq = K * speed / (2 pi r), wave phase = '
                'K * slot angle, so every drone flies the SAME 3D path, a quarter lap apart. K odd keeps the four heights '
                'a quarter wave apart (K = 4 would put all four at the same height)')
ap.add_argument('--height', type=float, default=1.0)
ap.add_argument('--cx', type=float, default=0.0)
ap.add_argument('--cy', type=float, default=-0.06)
ap.add_argument('--t-move', type=float, default=6.0)
ap.add_argument('--ramp-v', type=float, default=0.0, help='speed ramp, s (plan A, 27 Nov: 0 = full speed from T0)')
ap.add_argument('--ramp-w', type=float, default=0.0, help='wave fade, s (plan A: 0 = full amplitude from T0)')
ap.add_argument('--rate', type=float, default=1.0)
ap.add_argument('--out', default=None, help='also write the planned missions here (json)')
a = ap.parse_args()
if a.freq is None:
    a.freq = a.waves_per_lap * a.speed / (2 * math.pi * a.radius)
names = a.drones.split(',')
COL = {'drone1': (1.0, 0.6, 0.15), 'drone2': (0.3, 0.6, 1.0), 'drone3': (0.35, 0.9, 0.4), 'drone4': (0.95, 0.35, 0.85)}

rclpy.init()
node = Node('circle4_preview')
status = {}
for nm in names:
    node.create_subscription(String, f'/{nm}/elq/status', lambda m, nm=nm: status.__setitem__(nm, json.loads(m.data)), 10)
t = time.time()
while time.time() - t < 6.0 and len(status) < len(names):
    rclpy.spin_once(node, timeout_sec=0.05)
starts = [tuple(status[nm]['est'][:2]) if nm in status else None for nm in names]

base = M.circle(len(names), centre=(a.cx, a.cy), radius=a.radius, height=a.height, speed=a.speed, laps=a.laps,
                amp=a.amp, freq=a.freq, slot0=0.0, t_move=a.t_move, wave_k=a.waves_per_lap,
                ramp_v=a.ramp_v, ramp_w=a.ramp_w)
if all(s is not None for s in starts):
    mis, tsep, tmargin, tlen = M.assign_slots([base], starts, 0.45)
else:
    mis, tsep, tlen = base, None, None
    starts = [None] * len(names)
T_END = M.t_end(mis[0])
print(f'{a.waves_per_lap} waves per lap, fixed in space: every drone flies the same 3D path; ', end='')
print(f'circle r {a.radius} m around ({a.cx:+.2f}, {a.cy:+.2f}), {a.speed} m/s, {a.laps:g} lap(s), {T_END:.1f} s; '
      f'wave +-{a.amp * 100:.0f} cm at {a.freq:.3f} Hz around {a.height} m; drones always {M.min_separation(mis):.3f} m apart')
for nm, m, s in zip(names, mis, starts):
    p0 = M.evaluate(m, 0)[0]
    frm = f'from ({s[0]:+.2f}, {s[1]:+.2f}) ' if s else ''
    print(f'  {nm}: slot {math.degrees(m["m_slot"]) % 360:5.0f} deg {frm}to ({p0[0]:+.2f}, {p0[1]:+.2f}), '
          f'wave phase {math.degrees(m["m_wphase"]) % 360:5.0f} deg')
if tlen is not None:
    print(f'  moves to the slots: total {tlen:.2f} m, closest pair during the moves {tsep:.2f} m')
if a.out:
    json.dump({nm: m for nm, m in zip(names, mis)}, open(a.out, 'w'), indent=1)

pub_path = {nm: node.create_publisher(Path, f'/preview/{nm}/plan', 1) for nm in names}
pub_mk = node.create_publisher(MarkerArray, '/preview/markers', 1)
paths = {}
for nm, m in zip(names, mis):
    p = Path(); p.header.frame_id = 'world'
    for k in range(int(T_END / 0.05) + 1):
        q = M.evaluate(m, k * 0.05)[0]
        s = PoseStamped(); s.header.frame_id = 'world'
        s.pose.position.x, s.pose.position.y, s.pose.position.z = [float(v) for v in q]
        s.pose.orientation.w = 1.0
        p.poses.append(s)
    paths[nm] = p


def mk(i, typ, pos, rgb, scale, text=''):
    k = Marker(); k.header.frame_id = 'world'; k.ns = 'preview'; k.id = i; k.type = typ; k.action = Marker.ADD
    k.pose.position.x, k.pose.position.y, k.pose.position.z = [float(v) for v in pos]; k.pose.orientation.w = 1.0
    k.scale.x = k.scale.y = k.scale.z = scale
    k.color.r, k.color.g, k.color.b = [float(c) for c in rgb]; k.color.a = 1.0
    k.text = text
    return k


def quintic(p0, p1, v1, a1, T, t):
    t = min(max(t, 0.0), T)
    c3 = (20 * (p1 - p0) - 8 * v1 * T + a1 * T * T) / (2 * T ** 3)
    c4 = (-30 * (p1 - p0) + 14 * v1 * T - 2 * a1 * T * T) / (2 * T ** 4)
    c5 = (12 * (p1 - p0) - 6 * v1 * T + a1 * T * T) / (2 * T ** 5)
    return p0 + c3 * t ** 3 + c4 * t ** 4 + c5 * t ** 5


CYCLE = a.t_move + T_END + 3.0
t_start = time.time()
while rclpy.ok():
    now = node.get_clock().now().to_msg()
    tc = ((time.time() - t_start) * a.rate) % CYCLE
    tau = tc - a.t_move
    ma = MarkerArray()
    for i, (nm, m, s) in enumerate(zip(names, mis, starts)):
        paths[nm].header.stamp = now
        pub_path[nm].publish(paths[nm])
        p0 = M.evaluate(m, 0)[0]
        if tau < 0 and s is not None:
            P0, V0, A0 = M.evaluate(m, 0)
            hold = (s[0], s[1], min(a.height, 1.0))
            pos = tuple(quintic(hold[k], P0[k], V0[k], A0[k], a.t_move, tc) for k in range(3))
        else:
            pos = M.evaluate(m, max(tau, 0.0))[0]
        ma.markers.append(mk(10 + i, Marker.SPHERE, pos, COL.get(nm, (1, 1, 1)), 0.08))
        ma.markers.append(mk(20 + i, Marker.TEXT_VIEW_FACING, (pos[0], pos[1], pos[2] + 0.1), (0.9, 0.9, 0.9), 0.06, nm))
        if s is not None:
            ma.markers.append(mk(30 + i, Marker.CYLINDER, (s[0], s[1], 0.0), COL.get(nm, (1, 1, 1)), 0.06))
            ln = mk(40 + i, Marker.LINE_LIST, (0, 0, 0), (0.6, 0.6, 0.6), 0.005)
            ln.points = [Point(x=float(s[0]), y=float(s[1]), z=float(a.height)), Point(x=float(p0[0]), y=float(p0[1]), z=float(a.height))]
            ma.markers.append(ln)
    ma.markers.append(mk(1, Marker.SPHERE, (a.cx, a.cy, 0.0), (0.6, 0.6, 0.6), 0.03))
    lbl = f'move to slots {tc:4.1f} s' if tau < 0 else (f'mission t = {tau:5.1f} s / {T_END:.1f}' if tau <= T_END else 'end (loops)')
    ma.markers.append(mk(2, Marker.TEXT_VIEW_FACING, (a.cx, a.cy, a.height + a.amp + 0.25), (1, 1, 1), 0.07, lbl))
    for k in ma.markers:
        k.header.stamp = now
    pub_mk.publish(ma)
    rclpy.spin_once(node, timeout_sec=0.0)
    time.sleep(0.04)
