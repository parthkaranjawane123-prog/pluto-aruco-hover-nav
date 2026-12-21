#!/usr/bin/env python3
import collections
import math
import os
import sys

import rclpy
import rclpy.duration
import yaml
from geometry_msgs.msg import Pose, PoseArray, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64

GATE_XY_DM = 0.12
GATE_Z_DM = 0.60
GATE_VEL_WINDOW_S = 0.2
DEPTH_FIT_S = 0.8
DEPTH_FIT = os.environ.get('PLUTO_BRIDGE_DEPTHFIT', '0') == '1'
MEDIAN_N = 3
GATE_MAX_DROP = 5
MEDIAN_N = int(os.environ.get('PLUTO_BRIDGE_MEDIAN', 1))
GATE_ON = os.environ.get('PLUTO_BRIDGE_GATE', '0') == '1'
TRUTH_LOG = os.environ.get('PLUTO_BRIDGE_TRUTH_LOG', '')
VEL_WINDOW_S = 0.8


class Drone:
    def __init__(self, node, name, prefix):
        self.name = name
        self.pub_pose = node.create_publisher(PoseArray, f'/{name}/whycon/poses', 10)
        self.pub_vel = node.create_publisher(TwistStamped, f'/{name}/velocity', 10)
        self.pub_yaw = node.create_publisher(Float64, f'/{name}/tag/yaw', 10)
        node.create_subscription(PoseArray, f'{prefix}/apriltag/poses', self.on_pose, 10)
        node.create_subscription(Odometry, f'{prefix}/pluto/odometry', self.on_odom, qos_profile_sensor_data)
        self.node, self.n_pose, self.hist, self.v = node, 0, collections.deque(), [0.0, 0.0, 0.0]
        self.good, self.n_drop, self.drops = None, 0, 0
        self.v_gate = [0.0, 0.0, 0.0]
        self.win = collections.deque(maxlen=MEDIAN_N)
        self.truth = None
        self.zh = collections.deque()

    def on_pose(self, m):
        if not m.poses:
            return
        now = self.node.get_clock().now()
        age = 0.0
        if self.node.sim_now is not None:
            age = self.node.sim_now - (m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec)
            age = age if 0.0 <= age < 0.5 else 0.0
        stamp = now - rclpy.duration.Duration(seconds=age)
        self.node.ages.append(age)
        out = PoseArray()
        out.header.frame_id = m.header.frame_id
        out.header.stamp = stamp.to_msg()
        for p in m.poses:
            q = Pose()
            q.position.x, q.position.y, q.position.z = p.position.x * 10.0, p.position.y * 10.0, p.position.z * 10.0
            q.orientation = p.orientation
            out.poses.append(q)
        raw = out.poses[0].position
        t_raw = stamp.nanoseconds * 1e-9
        if TRUTH_LOG and self.truth is not None and self.node.sim_now is not None:
            self.node.truth_f.write(f'{self.node.sim_now:.3f},{self.name},{raw.x:.4f},{raw.y:.4f},{raw.z:.4f},'
                                    f'{self.truth[0]:.4f},{self.truth[1]:.4f},{self.truth[2]:.4f}\n')
        rx, ry = raw.x, raw.y
        if DEPTH_FIT and raw.z > 1.0:
            self.zh.append((t_raw, raw.z))
            while self.zh and t_raw - self.zh[0][0] > DEPTH_FIT_S:
                self.zh.popleft()
            if len(self.zh) >= 6:
                ts = [h[0] - t_raw for h in self.zh]
                tm = sum(ts) / len(ts)
                stt = sum((a - tm) ** 2 for a in ts)
                zm = sum(h[1] for h in self.zh) / len(self.zh)
                slope = sum((a - tm) * (h[1] - zm) for a, h in zip(ts, self.zh)) / stt if stt > 1e-9 else 0.0
                z_fit = zm - slope * tm
                if abs(z_fit - raw.z) < 3.0:
                    rx, ry = raw.x / raw.z * z_fit, raw.y / raw.z * z_fit
        self.win.append((t_raw, rx, ry, raw.z, stamp, out.poses[0].orientation))
        if len(self.win) < MEDIAN_N:
            return
        mid = self.win[MEDIAN_N // 2]
        med = [sorted(w[k] for w in self.win)[MEDIAN_N // 2] for k in (1, 2, 3)]
        out.header.stamp = mid[4].to_msg()
        out.poses = [Pose()]
        out.poses[0].position.x, out.poses[0].position.y, out.poses[0].position.z = med
        out.poses[0].orientation = mid[5]
        t, p = mid[0], out.poses[0].position
        if GATE_ON and self.good is not None and self.n_drop < GATE_MAX_DROP:
            dt = max(0.0, min(0.5, t - self.good[0]))
            pred = [self.good[k + 1] + self.v_gate[k] * dt for k in range(3)]
            if (abs(p.x - pred[0]) > GATE_XY_DM or abs(p.y - pred[1]) > GATE_XY_DM
                    or abs(p.z - pred[2]) > GATE_Z_DM):
                self.n_drop += 1
                self.drops += 1
                return
        self.n_drop = 0
        self.good = (t, p.x, p.y, p.z)
        self.pub_pose.publish(out)
        self.n_pose += 1
        self.hist.append((t, p.x, p.y, p.z))
        while self.hist and t - self.hist[0][0] > VEL_WINDOW_S:
            self.hist.popleft()
        if len(self.hist) >= 3:
            ts = [h[0] - t for h in self.hist]
            tm = sum(ts) / len(ts)
            stt = sum((x - tm) ** 2 for x in ts)
            if stt > 1e-9:
                for k in range(3):
                    vals = [h[k + 1] for h in self.hist]
                    vm = sum(vals) / len(vals)
                    self.v[k] = sum((x - tm) * (v - vm) for x, v in zip(ts, vals)) / stt
        recent = [h for h in self.hist if t - h[0] <= GATE_VEL_WINDOW_S]
        if len(recent) >= 3:
            ts = [h[0] - t for h in recent]
            tm = sum(ts) / len(ts)
            stt = sum((x - tm) ** 2 for x in ts)
            if stt > 1e-9:
                for k in range(3):
                    vals = [h[k + 1] for h in recent]
                    vm = sum(vals) / len(vals)
                    self.v_gate[k] = sum((x - tm) * (v - vm) for x, v in zip(ts, vals)) / stt
        tw = TwistStamped()
        tw.header = out.header
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = self.v
        self.pub_vel.publish(tw)

    def on_odom(self, m):
        q = m.pose.pose.position
        self.truth = (q.x, q.y, q.z)
        o = m.pose.pose.orientation
        yaw_enu = math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        self.pub_yaw.publish(Float64(data=math.degrees(yaw_enu)))


class SwarmBridge(Node):
    def __init__(self, drones):
        super().__init__('lqr_swarm_bridge')
        self.sim_now, self.ages = None, []
        self.truth_f = open(TRUTH_LOG, 'w', buffering=1) if TRUTH_LOG else None
        if self.truth_f:
            self.truth_f.write('t_sim,name,cam_x_dm,cam_y_dm,cam_z_dm,gz_x_m,gz_y_m,gz_z_m\n')
        if self.get_parameter('use_sim_time').value:
            self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.drones = []
        for d in drones:
            prefix = f"/{d['namespace']}" if d.get('namespace') else ''
            self.drones.append(Drone(self, str(d['name']), prefix))
            self.get_logger().info(f"{d['name']}: {prefix}/apriltag/poses (m) -> /{d['name']}/whycon/poses (dm), "
                                   f"{prefix}/pluto/odometry -> /{d['name']}/tag/yaw")
        self.create_timer(5.0, self.report)

    def on_clock(self, m):
        self.sim_now = m.clock.sec + 1e-9 * m.clock.nanosec

    def report(self):
        rates = ', '.join(f'{d.name} {d.n_pose / 5.0:.0f}' + (f' ({d.drops} outliers dropped)' if d.drops else '')
                          for d in self.drones)
        lat = (f', camera delay median {1000 * sorted(self.ages)[len(self.ages) // 2]:.0f} ms' if self.ages else '')
        self.ages = []
        self.get_logger().info(f'poses/s: {rates}{lat}')
        for d in self.drones:
            d.n_pose, d.drops = 0, 0


def main():
    path = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('-')
                              else '~/.ros/pluto_swarm.yaml')
    drones = yaml.safe_load(open(path))['drones']
    rclpy.init()
    node = SwarmBridge(drones)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
