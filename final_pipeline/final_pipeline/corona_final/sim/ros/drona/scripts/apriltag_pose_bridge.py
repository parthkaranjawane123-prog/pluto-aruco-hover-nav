#!/usr/bin/env python3
import os
import re

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

SWARM_FILE = os.path.join(os.path.expanduser('~'), '.ros', 'pluto_swarm.yaml')
TAG_FRAME_RE = re.compile(r'^(?:tag)?(\d+h\d+):(\d+)$')


def load_swarm(path):
    try:
        with open(path) as f:
            drones = (yaml.safe_load(f) or {}).get('drones') or []
    except (OSError, yaml.YAMLError):
        return None
    return {int(d['tag_id']): (d.get('namespace') or '') for d in drones} or None


def load_swarm_names(path):
    try:
        with open(path) as f:
            drones = (yaml.safe_load(f) or {}).get('drones') or []
    except (OSError, yaml.YAMLError):
        return {}
    return {int(d['tag_id']): str(d['name']) for d in drones}


def tag_poses(msg, family):
    out = []
    for tf in msg.transforms:
        m = TAG_FRAME_RE.match(tf.child_frame_id)
        if not m or (family and m.group(1) != family):
            continue
        p = Pose()
        p.position.x = tf.transform.translation.x
        p.position.y = tf.transform.translation.y
        p.position.z = tf.transform.translation.z
        p.orientation = tf.transform.rotation
        out.append((int(m.group(2)), tf.header, p))
    return out


class AprilTagPoseBridge(Node):
    def __init__(self):
        super().__init__('apriltag_pose_bridge')
        self.family = self.declare_parameter('family', '16h5').value
        self.swarm_file = self.declare_parameter('swarm_file', SWARM_FILE).value
        self.only_tag = int(self.declare_parameter('tag_id', -1).value)
        self.pubs = {}
        self.swarm, self.swarm_mtime = None, None
        self.reload_swarm()
        self.create_timer(1.0, self.reload_swarm)
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(TFMessage, '/tf', self.on_tf, tf_qos)

    def pub_for(self, namespace):
        topic = f'/{namespace}/apriltag/poses' if namespace else '/apriltag/poses'
        if topic not in self.pubs:
            self.pubs[topic] = self.create_publisher(PoseArray, topic, 10)
        return self.pubs[topic]

    def reload_swarm(self):
        try:
            mtime = os.path.getmtime(self.swarm_file)
        except OSError:
            mtime = None
        if mtime == self.swarm_mtime:
            return
        self.swarm_mtime = mtime
        self.swarm = load_swarm(self.swarm_file) if mtime else None
        if self.swarm:
            for tag, ns in sorted(self.swarm.items(), key=lambda kv: kv[1]):
                self.get_logger().info(f'tag {tag:2d} -> {self.pub_for(ns).topic_name}')
        else:
            self.get_logger().info('no drone list (single drone): all tags -> /apriltag/poses'
                                   + (f' (only tag {self.only_tag})' if self.only_tag >= 0 else ''))
            self.pub_for('')

    def on_tf(self, msg):
        found = tag_poses(msg, self.family)
        if not found:
            return
        groups = {}
        for tag, header, pose in found:
            if self.swarm:
                if tag not in self.swarm:
                    continue
                ns = self.swarm[tag]
            else:
                if self.only_tag >= 0 and tag != self.only_tag:
                    continue
                ns = ''
            arr = groups.get(ns)
            if arr is None:
                arr = groups[ns] = PoseArray()
                arr.header = header
            arr.poses.append(pose)
        for ns, arr in groups.items():
            self.pub_for(ns).publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagPoseBridge()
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
