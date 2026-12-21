#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'swarm'))
import elq_mission as mission

ap = argparse.ArgumentParser()
ap.add_argument('name')
ap.add_argument('--out', default='.')
a = ap.parse_args()
nm = a.name


class Viz(Node):
    def __init__(self):
        super().__init__(f'circle_viz_{nm}')
        self.mis, self.ref, self.cam, self.floor, self.f0 = {}, None, None, None, []
        self.flown = Path(); self.flown.header.frame_id = 'world'
        self.p_plan = self.create_publisher(Path, f'/viz/{nm}/plan', 1)
        self.p_flown = self.create_publisher(Path, f'/viz/{nm}/flown', 1)
        self.p_mk = self.create_publisher(MarkerArray, f'/viz/{nm}/markers', 1)
        self.create_subscription(String, f'/{nm}/elq/params', self.on_par, 10)
        self.create_subscription(String, f'/{nm}/elq/status', self.on_status, 10)
        self.create_subscription(PoseArray, f'/{nm}/whycon/raw', self.on_cam, 10)
        self.create_timer(0.1, self.tick)
        self.plan = None
        self.state = None

    def on_par(self, m):
        d = json.loads(m.data)
        if not any(k.startswith('m_') for k in d):
            return
        self.mis.update(d)
        json.dump(self.mis, open(os.path.join(a.out, f'mission_{nm}.json'), 'w'), indent=1)
        T = mission.t_end(self.mis)
        p = Path(); p.header.frame_id = 'world'
        for k in range(int(T / 0.05) + 1):
            q = mission.evaluate(self.mis, k * 0.05)[0]
            s = PoseStamped(); s.header.frame_id = 'world'
            s.pose.position.x, s.pose.position.y, s.pose.position.z = float(q[0]), float(q[1]), float(q[2])
            s.pose.orientation.w = 1.0
            p.poses.append(s)
        self.plan = p
        self.get_logger().info(f'mission received: {T:.1f} s, written to mission_{nm}.json')

    def on_status(self, m):
        s = json.loads(m.data)
        self.ref = s.get('ref'); self.state = s.get('state')

    def on_cam(self, m):
        if not m.poses:
            return
        q = m.poses[0].position
        x, y, zc = q.x / 10.0, q.y / 10.0, q.z / 10.0
        if self.floor is None:
            self.f0.append(zc)
            if len(self.f0) >= 60:
                self.floor = sorted(self.f0)[len(self.f0) // 2]
            return
        self.cam = (x, y, self.floor - zc)
        if self.state in ('RAMP', 'CLIMB', 'HOLD', 'MISSION', 'LAND'):
            s = PoseStamped(); s.header.frame_id = 'world'
            s.pose.position.x, s.pose.position.y, s.pose.position.z = self.cam
            s.pose.orientation.w = 1.0
            self.flown.poses.append(s)

    def sphere(self, i, p, rgb, size=0.06):
        k = Marker(); k.header.frame_id = 'world'; k.ns = nm; k.id = i; k.type = Marker.SPHERE; k.action = Marker.ADD
        k.pose.position.x, k.pose.position.y, k.pose.position.z = [float(v) for v in p]; k.pose.orientation.w = 1.0
        k.scale.x = k.scale.y = k.scale.z = size
        k.color.r, k.color.g, k.color.b = rgb; k.color.a = 1.0
        return k

    def tick(self):
        now = self.get_clock().now().to_msg()
        if self.plan:
            self.plan.header.stamp = now; self.p_plan.publish(self.plan)
        self.flown.header.stamp = now; self.p_flown.publish(self.flown)
        ma = MarkerArray()
        if self.cam:
            ma.markers.append(self.sphere(0, self.cam, (0.2, 0.9, 0.3)))
        if self.ref:
            ma.markers.append(self.sphere(1, self.ref, (0.95, 0.25, 0.2), 0.04))
        if self.mis:
            ma.markers.append(self.sphere(2, (self.mis['m_cx'], self.mis['m_cy'], 0.0), (0.7, 0.7, 0.7), 0.03))
        for k in ma.markers:
            k.header.stamp = now
        self.p_mk.publish(ma)


rclpy.init()
n = Viz()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
