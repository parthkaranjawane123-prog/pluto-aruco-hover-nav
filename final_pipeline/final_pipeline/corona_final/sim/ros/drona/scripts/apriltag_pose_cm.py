#!/usr/bin/env python3
import subprocess
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage

from apriltag_pose_bridge import SWARM_FILE, load_swarm_names, tag_poses

TOPIC_PREFIX = '/apriltag/position_cm/'
STALE_S = 0.5


class AprilTagPoseCm(Node):
    def __init__(self):
        super().__init__('apriltag_pose_cm')
        self.family = self.declare_parameter('family', '16h5').value
        swarm_file = self.declare_parameter('swarm_file', SWARM_FILE).value
        use_rqt = bool(self.declare_parameter('rqt', True).value)
        self.names = load_swarm_names(swarm_file)
        self.pubs, self.last = {}, {}
        for tag in sorted(self.names, key=lambda t: self.names[t]):
            self.pub_for(tag)
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))
        self.create_timer(0.5, self.print_table)
        self.rqt = None
        if use_rqt:
            if not self.names:
                self.get_logger().warn('no drone list: rqt_plot opens once, add tag topics in its box')
            topics = [f'{TOPIC_PREFIX}{n}/{a}' for n in sorted(self.names.values()) for a in 'xyz']
            self.rqt = subprocess.Popen(['ros2', 'run', 'rqt_plot', 'rqt_plot', *topics])

    def name(self, tag):
        return self.names.get(tag, f'tag_{tag}')

    def pub_for(self, tag):
        if tag not in self.pubs:
            topic = TOPIC_PREFIX + self.name(tag)
            self.pubs[tag] = self.create_publisher(Point, topic, 10)
            self.get_logger().info(f'tag {tag} -> {topic}  [x_cm, y_cm, z_cm]')
        return self.pubs[tag]

    def on_tf(self, msg):
        now = time.monotonic()
        for tag, _header, pose in tag_poses(msg, self.family):
            p = Point(x=pose.position.x * 100.0, y=pose.position.y * 100.0, z=pose.position.z * 100.0)
            self.pub_for(tag).publish(p)
            self.last[tag] = (now, p)

    def print_table(self):
        now = time.monotonic()
        tags = sorted(set(self.names) | set(self.last), key=self.name)
        if not tags:
            print('waiting for AprilTag TF on /tf ...', flush=True)
            return
        lines = [f'{"drone":<10}{"tag":>4}{"x_cm":>10}{"y_cm":>10}{"z_cm":>10}']
        for tag in tags:
            t, p = self.last.get(tag, (None, None))
            if p is None or now - t > STALE_S:
                lines.append(f'{self.name(tag):<10}{tag:>4}{"not seen":>30}')
            else:
                lines.append(f'{self.name(tag):<10}{tag:>4}{p.x:>10.2f}{p.y:>10.2f}{p.z:>10.2f}')
        print('\n'.join(lines) + '\n', flush=True)

    def close(self):
        if self.rqt and self.rqt.poll() is None:
            self.rqt.terminate()


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagPoseCm()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
