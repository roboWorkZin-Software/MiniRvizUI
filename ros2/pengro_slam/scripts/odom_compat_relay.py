#!/usr/bin/env python3

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class FilteredOdomCompatibilityRelay(Node):
    def __init__(self):
        super().__init__('filtered_odom_compat_relay')
        self._publisher = self.create_publisher(Odometry, '/odom', 10)
        self._subscription = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self._publisher.publish,
            10,
        )


def main(args=None):
    rclpy.init(args=args)
    node = FilteredOdomCompatibilityRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
