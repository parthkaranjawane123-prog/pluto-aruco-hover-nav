#!/usr/bin/env python3
import json
import math
import os
import sys

import rclpy
from drona.msg import ControlState
from geometry_msgs.msg import PointStamped, PoseStamped
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'swarm'))
import elq_mission as mission

STATE = {'RAMP': ControlState.TAKEOFF, 'CLIMB': ControlState.TAKEOFF, 'HOLD': ControlState.FLYING,
         'MISSION': ControlState.FLYING, 'STREAM': ControlState.FLYING, 'LAND': ControlState.LANDING,
         'IDLE': ControlState.ARMED}


class Bridge(Node):
    def __init__(self, names):
        super().__init__('elq_viz_bridge')
        self.st = {n: None for n in names}
        self.pub_cs, self.pub_tg, self.pub_plan = {}, {}, {}
        for n in names:
            self.pub_cs[n] = self.create_publisher(ControlState, f'/{n}/drone/control_state', 10)
            self.pub_tg[n] = self.create_publisher(PointStamped, f'/swarm/{n}/target', 10)
            self.pub_plan[n] = self.create_publisher(Path, f'/swarm/{n}/plan', 1)
            self.create_subscription(String, f'/{n}/elq/status', lambda m, n=n: self.on_status(n, m), 10)
            self.create_subscription(PoseArray, f'/{n}/whycon/poses', lambda m, n=n: self.on_pose(n, m), 20)
            self.create_subscription(String, f'/{n}/elq/params', lambda m, n=n: self.on_params(n, m), 10)
        self.plans = {}
        self.create_timer(1.0, self.republish_plans)
        self.get_logger().info(f'elq_viz_bridge: {names}')

    def on_status(self, n, m):
        s = json.loads(m.data)
        self.st[n] = s
        if s['state'] in ('HOLD', 'MISSION', 'STREAM', 'CLIMB', 'LAND'):
            p = PointStamped()
            p.header.stamp = self.get_clock().now().to_msg()
            p.header.frame_id = 'swarm'
            p.point.x, p.point.y, p.point.z = (float(v * 100.0) for v in s['ref'])
            self.pub_tg[n].publish(p)

    def on_pose(self, n, m):
        s = self.st[n]
        if not m.poses or s is None or s.get('floor') is None:
            return
        q = m.poses[0].position
        cs = ControlState()
        cs.header.stamp = self.get_clock().now().to_msg()
        cs.state = STATE.get(s['state'], ControlState.DISARMED)
        cs.est_x_m, cs.est_y_m, cs.est_h_m = q.x / 10.0, q.y / 10.0, (s['floor'] - q.z) / 10.0
        ref = s['ref']
        cs.tgt_x_m, cs.tgt_y_m, cs.tgt_h_m = float(ref[0]), float(ref[1]), float(ref[2])
        self.pub_cs[n].publish(cs)

    def on_params(self, n, m):
        v = json.loads(m.data)
        if 'm_type' not in v:
            return
        try:
            T = mission.t_end(v)
            path = Path()
            path.header.frame_id = 'swarm'
            k_n = max(2, int(T * 10))
            for k in range(k_n + 1):
                p = mission.evaluate(v, T * k / k_n)[0]
                ps = PoseStamped()
                ps.header.frame_id = 'swarm'
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(p[0]), float(-p[1]), float(p[2])
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.plans[n] = path
            self.republish_plans()
        except Exception as e:
            self.get_logger().warn(f'{n}: plan not drawn: {e}')

    def republish_plans(self):
        for n, p in self.plans.items():
            p.header.stamp = self.get_clock().now().to_msg()
            self.pub_plan[n].publish(p)


def main():
    rclpy.init()
    node = Bridge(sys.argv[1].split(','))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
