#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray


class OdomPoseAdapter(Node):

    def __init__(self):
        super().__init__('odom_pose_adapter')

        self.drones = [
            {
                'id': 1,
                'input': '/pluto/odometry',
                'output': '/apriltag/poses'
            },
            {
                'id': 2,
                'input': '/pluto_2/pluto/odometry',
                'output': '/pluto_2/apriltag/poses'
            },
            {
                'id': 3,
                'input': '/pluto_3/pluto/odometry',
                'output': '/pluto_3/apriltag/poses'
            },
            {
                'id': 4,
                'input': '/pluto_4/pluto/odometry',
                'output': '/pluto_4/apriltag/poses'
            }
        ]

        self.publishers_list = []
        self.subscribers_list = []

        for drone in self.drones:

            publisher = self.create_publisher(
                PoseArray,
                drone['output'],
                10
            )

            subscriber = self.create_subscription(
                Odometry,
                drone['input'],
                lambda msg, pub=publisher: self.odom_callback(msg, pub),
                10
            )

            self.publishers_list.append(publisher)
            self.subscribers_list.append(subscriber)

            self.get_logger().info(
                f"Drone {drone['id']}: "
                f"{drone['input']} -> {drone['output']}"
            )

        self.get_logger().info(
            'Odometry Pose Adapter started for 4 drones.'
        )

    def odom_callback(self, msg, publisher):

        pose_array = PoseArray()

        pose_array.header = msg.header

        pose_array.poses.append(msg.pose.pose)

        publisher.publish(pose_array)


def main(args=None):

    rclpy.init(args=args)

    node = OdomPoseAdapter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
