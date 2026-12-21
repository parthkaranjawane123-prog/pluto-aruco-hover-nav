#!/usr/bin/env python3
import time

import cv2
import rclpy
from rclpy.serialization import deserialize_message
from apriltag_msgs.msg import AprilTagDetectionArray
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

from apriltag_pose_bridge import SWARM_FILE, load_swarm_names, tag_poses

FONT = cv2.FONT_HERSHEY_SIMPLEX
TEXT = (0, 0, 0)
OUTLINE = (0, 200, 0)


class AprilTagPoseOverlay(Node):
    def __init__(self):
        super().__init__('apriltag_pose_overlay')
        self.family = self.declare_parameter('family', '16h5').value
        self.swarm_file = self.declare_parameter('swarm_file', SWARM_FILE).value
        image = self.declare_parameter('image', '/image_raw').value
        out = self.declare_parameter('output', '/apriltag/image_pose').value
        self.scale = float(self.declare_parameter('font_scale', 0.0).value)
        self.min_dt = 1.0 / max(float(self.declare_parameter('max_rate', 10.0).value), 0.1)
        self.out_scale = float(self.declare_parameter('output_scale', 0.5).value)
        self.draw_tags = bool(self.declare_parameter('draw_tags', True).value)
        self.last_t = 0.0
        self.bridge = CvBridge()
        self.names = load_swarm_names(self.swarm_file)
        self.create_timer(2.0, self.reload_names)
        self.dets = {}
        self.last_dets = {}
        self.poses = {}
        self.pub = self.create_publisher(Image, out, 1)
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))
        self.create_subscription(AprilTagDetectionArray, '/apriltag/detections', self.on_dets, 10)
        self.create_subscription(Image, image, self.on_raw_image, 1, raw=True)
        self.get_logger().info(f'{image} + /apriltag/detections + /tf -> {out}')

    def reload_names(self):
        self.names = load_swarm_names(self.swarm_file)

    def on_tf(self, msg):
        for tag, _h, p in tag_poses(msg, self.family):
            self.poses[tag] = (p.position.x, p.position.y, p.position.z)

    def on_dets(self, msg):
        d = {det.id: det for det in msg.detections}
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.dets[key] = d
        self.last_dets = d
        while len(self.dets) > 30:
            self.dets.pop(next(iter(self.dets)))

    def on_raw_image(self, data):
        now = time.monotonic()
        if now - self.last_t < self.min_dt or self.pub.get_subscription_count() == 0:
            return
        self.last_t = now
        self.on_image(deserialize_message(data, Image))

    def on_image(self, msg):
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        dets = self.dets.get(key, self.last_dets)
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cannot convert image: {e}', throttle_duration_sec=5.0)
            return
        k = self.out_scale
        if k != 1.0:
            img = cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        scale = self.scale or max(0.3, img.shape[1] / 5700.0)
        for tag, det in dets.items():
            cx, cy = det.centre.x * k, det.centre.y * k
            if self.draw_tags:
                pts = [(int(round(c.x * k)), int(round(c.y * k))) for c in det.corners]
                for a, b in zip(pts, pts[1:] + pts[:1]):
                    cv2.line(img, a, b, OUTLINE, 1, cv2.LINE_AA)
                cv2.putText(img, str(tag), (max(pts, key=lambda q: q[0])[0] + 3, min(q[1] for q in pts) + 8),
                            FONT, scale, OUTLINE, 1, cv2.LINE_AA)
            p = self.poses.get(tag)
            if p is None:
                continue
            text = f'[{p[0] * 100:.1f} {p[1] * 100:.1f} {p[2] * 100:.1f}]'
            (w, h), _ = cv2.getTextSize(text, FONT, scale, 1)
            org = (int(cx - w / 2), int(cy + 50 * k + h))
            cv2.putText(img, text, org, FONT, scale, TEXT, 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagPoseOverlay()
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
