#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class OdomCovarianceInjector(Node):
    def __init__(self):
        super().__init__('odom_covariance_injector')

        # Subscribe to the raw bridge output
        self.subscription = self.create_subscription(
            Odometry,
            'odom_gz',                       # relative: /odom_gz, or /<robot>/odom_gz in a namespace
            self.odom_callback,
            10
        )

        # Publish the corrected odometry for the EKF
        self.publisher = self.create_publisher(
            Odometry,
            'odom',
            10
        )

        self.get_logger().info(f"Odom Covariance Injector started. Listening to "
                               f"{self.subscription.topic_name} -> Publishing to {self.publisher.topic_name}")

    def odom_callback(self, msg: Odometry):

        # [0] = X, [7] = Y, [14] = Z
        # [21] = Roll, [28] = Pitch, [35] = Yaw

        msg.pose.covariance[0] = 0.01
        msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.01

        msg.twist.covariance[0] = 0.01
        msg.twist.covariance[7] = 0.00001
        msg.twist.covariance[35] = 0.05

        # Publish the modified message
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomCovarianceInjector()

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