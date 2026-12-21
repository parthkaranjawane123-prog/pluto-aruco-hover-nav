#!/usr/bin/env python3
import math
import os
import time
from collections import deque

import rclpy
import yaml
from builtin_interfaces.msg import Duration
from drona.msg import ControlState
from geometry_msgs.msg import Point, PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

COLOURS = [(0.12, 0.47, 0.71), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16), (0.58, 0.40, 0.74),
           (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.09, 0.75, 0.81), (0.74, 0.74, 0.13),
           (0.50, 0.50, 0.50), (0.00, 0.00, 0.55)]


def to_viz(x, y, h):
    return Point(x=float(x), y=float(-y), z=float(h))


def wave_order(pts):
    pts = list(pts)
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    if min(max(xs) - min(xs), max(ys) - min(ys)) < 0.15:
        return sorted(pts, key=lambda p: (p[0], p[1]) if max(xs) - min(xs) >= max(ys) - min(ys) else (p[1], p[0]))
    cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
    ring = sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))
    return ring + ring[:1]


class SwarmViz(Node):
    def __init__(self):
        super().__init__('swarm_viz')
        swarm_file = os.path.expanduser(self.declare_parameter('swarm_file', '~/.ros/pluto_swarm.yaml').value)
        self.trail_s = float(self.declare_parameter('trail_s', 12.0).value)
        rate = float(self.declare_parameter('rate_hz', 20.0).value)
        self.chart_s = float(self.declare_parameter('chart_s', 30.0).value)
        self.chart_w = float(self.declare_parameter('chart_width_m', 2.4).value)
        self.chart_y = float(self.declare_parameter('chart_y_m', 0.9).value)
        with open(swarm_file) as f:
            drones = (yaml.safe_load(f) or {}).get('drones') or []
        if not drones:
            raise RuntimeError(f'no drones in {swarm_file}')
        self.names = [str(d['name']) for d in drones]
        self.cmd, self.est, self.plan = {}, {}, {}
        self.cmd_trail = {n: deque() for n in self.names}
        self.est_trail = {n: deque() for n in self.names}
        self.meas_pubs = {}
        for d in drones:
            name, pre = str(d['name']), (f"/{d['namespace']}" if d.get('namespace') else '')
            self.create_subscription(PointStamped, f'/swarm/{name}/target',
                                     lambda m, n=name: self.on_cmd(n, m), 10)
            self.create_subscription(ControlState, f'{pre}/drone/control_state',
                                     lambda m, n=name: self.on_state(n, m), 10)
            self.meas_pubs[name] = self.create_publisher(PointStamped, f'/swarm/{name}/measured', 10)
            self.create_subscription(NavPath, f'/swarm/{name}/plan', lambda m, n=name: self.on_plan(n, m),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
        self.shared_plan = None
        self.create_subscription(NavPath, '/swarm/plan', self.on_shared_plan,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
        self.pub = self.create_publisher(MarkerArray, '/swarm/viz', 1)
        self.create_timer(1.0 / rate, self.draw)
        self.get_logger().info(f'swarm_viz: {self.names} -> /swarm/viz (RViz fixed frame "swarm")')

    def on_cmd(self, name, m):
        p = (m.point.x / 100.0, m.point.y / 100.0, m.point.z / 100.0)
        if p[2] <= 0.06:
            return
        self.cmd[name] = p
        self._push(self.cmd_trail[name], p)

    def on_shared_plan(self, m):
        first = self.shared_plan is None
        self.shared_plan = [ps.pose.position for ps in m.poses]
        if first:
            self.get_logger().info(f'shared trajectory received ({len(self.shared_plan)} points)')

    def on_plan(self, name, m):
        first = name not in self.plan
        self.plan[name] = [ps.pose.position for ps in m.poses]
        if first:
            self.get_logger().info(f'{name}: planned trajectory received ({len(self.plan[name])} points)')

    def on_state(self, name, m):
        if m.state not in (ControlState.TAKEOFF, ControlState.FLYING, ControlState.LANDING):
            return
        p = (m.est_x_m, m.est_y_m, m.est_h_m)
        if not all(v == v for v in p):
            return
        self.est[name] = p
        self._push(self.est_trail[name], p)
        out = PointStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'swarm'
        out.point = Point(x=float(p[0] * 100), y=float(p[1] * 100), z=float(p[2] * 100))
        self.meas_pubs[name].publish(out)

    def _push(self, trail, p):
        now = time.monotonic()
        if not trail or now - trail[-1][0] >= 0.05:
            trail.append((now, p))
        while trail and now - trail[0][0] > self.trail_s:
            trail.popleft()

    def marker(self, ns, mid, kind, rgba, scale):
        m = Marker()
        m.header.frame_id = 'swarm'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        m.lifetime = Duration(sec=1)
        return m

    def draw(self):
        arr = MarkerArray()
        now = time.monotonic()
        plan_now = now - getattr(self, 'plan_drawn', 0.0) >= 1.0
        if plan_now:
            self.plan_drawn = now
        for i, name in enumerate(self.names):
            r, g, b = COLOURS[i % len(COLOURS)]
            if len(self.plan.get(name, [])) >= 2 and plan_now:
                line = self.marker('planned', i, Marker.LINE_STRIP, (r, g, b, 0.55), (0.008, 0.0, 0.0))
                line.lifetime = Duration(sec=3)
                line.points = self.plan[name]
                arr.markers.append(line)
            if name in self.est:
                body = self.marker('followed', i, Marker.SPHERE, (r, g, b, 0.95), (0.10, 0.10, 0.05))
                body.pose.position = to_viz(*self.est[name])
                arr.markers.append(body)
                label = self.marker('name', i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), (0.0, 0.0, 0.07))
                label.pose.position = to_viz(*self.est[name])
                label.pose.position.z += 0.10
                label.text = name
                arr.markers.append(label)
            if name in self.cmd:
                cmd = self.marker('commanded', i, Marker.SPHERE, (1.0, 1.0, 1.0, 0.8), (0.045, 0.045, 0.045))
                cmd.pose.position = to_viz(*self.cmd[name])
                arr.markers.append(cmd)
            for ns, trail, rgba, w in (('followed_trail', self.est_trail[name], (r, g, b, 0.9), 0.012),
                                       ('commanded_trail', self.cmd_trail[name],
                                        (0.5 + r / 2, 0.5 + g / 2, 0.5 + b / 2, 0.7), 0.005)):
                if len(trail) >= 2:
                    line = self.marker(ns, i, Marker.LINE_STRIP, rgba, (w, 0.0, 0.0))
                    line.points = [to_viz(*p) for _, p in trail]
                    arr.markers.append(line)
        if self.shared_plan and len(self.shared_plan) >= 2 and plan_now:
            line = self.marker('trajectory', 0, Marker.LINE_STRIP, (1.0, 1.0, 1.0, 0.85), (0.012, 0.0, 0.0))
            line.lifetime = Duration(sec=3)
            line.points = self.shared_plan
            arr.markers.append(line)
        for ns, pts, rgba, w in (('wave_followed', self.est, (1.0, 0.55, 0.0, 1.0), 0.015),
                                 ('wave_commanded', self.cmd, (1.0, 1.0, 1.0, 0.6), 0.006)):
            if len(pts) >= 2 and not self.shared_plan:
                line = self.marker(ns, 0, Marker.LINE_STRIP, rgba, (w, 0.0, 0.0))
                line.points = [to_viz(*p) for p in wave_order(pts.values())]
                arr.markers.append(line)
        self.draw_chart(arr)
        self.pub.publish(arr)

    def draw_chart(self, arr):
        now = time.monotonic()
        x0, w, y = -self.chart_w / 2.0, self.chart_w, self.chart_y
        tx = lambda t: x0 + (t - (now - self.chart_s)) / self.chart_s * w
        for k, h in enumerate((0.5, 1.0, 1.5)):
            ref = self.marker('chart_axes', k, Marker.LINE_STRIP, (0.6, 0.6, 0.6, 0.35), (0.004, 0.0, 0.0))
            ref.points = [Point(x=x0, y=y, z=h), Point(x=x0 + w, y=y, z=h)]
            arr.markers.append(ref)
            lab = self.marker('chart_axes', 10 + k, Marker.TEXT_VIEW_FACING, (0.8, 0.8, 0.8, 0.8), (0.0, 0.0, 0.05))
            lab.pose.position = Point(x=x0 - 0.12, y=y, z=h)
            lab.text = f'{h:.1f}m'
            arr.markers.append(lab)
        title = self.marker('chart_axes', 20, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 0.9), (0.0, 0.0, 0.06))
        title.pose.position = Point(x=0.0, y=y, z=1.75)
        title.text = f'HEIGHT-vs-TIME_last_{self.chart_s:.0f}s_(colour=flown,white=commanded)'
        arr.markers.append(title)
        for i, name in enumerate(self.names):
            r, g, b = COLOURS[i % len(COLOURS)]
            for ns, trail, rgba, wd in (('chart_followed', self.est_trail[name], (r, g, b, 1.0), 0.012),
                                        ('chart_commanded', self.cmd_trail[name], (1.0, 1.0, 1.0, 0.6), 0.004)):
                pts = [Point(x=tx(t), y=y, z=float(p[2])) for t, p in trail if t >= now - self.chart_s]
                if len(pts) >= 2:
                    line = self.marker(ns, i, Marker.LINE_STRIP, rgba, (wd, 0.0, 0.0))
                    line.points = pts
                    arr.markers.append(line)
            if self.est_trail[name] and self.est_trail[name][-1][0] >= now - self.chart_s:
                lab = self.marker('chart_names', i, Marker.TEXT_VIEW_FACING, (r, g, b, 1.0), (0.0, 0.0, 0.05))
                lab.pose.position = Point(x=x0 + w + 0.15, y=y, z=float(self.est_trail[name][-1][1][2]))
                lab.text = name
                arr.markers.append(lab)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
