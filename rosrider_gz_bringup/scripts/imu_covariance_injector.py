#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class ImuCovarianceInjector(Node):

    def __init__(self):
        super().__init__('imu_covariance_injector')
        self.sub = self.create_subscription(Imu, '/imu/data_gz', self.imu_callback, 10)
        self.pub = self.create_publisher(Imu, '/imu/data', 10)
        self.get_logger().info('Injecting variance: /imu/data_gz -> /imu/data')

    def imu_callback(self, msg: Imu):

        clean_msg = msg

        clean_msg.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        #clean_msg.orientation.x = 0.0
        #clean_msg.orientation.y = 0.0
        #clean_msg.orientation.z = 0.0
        #clean_msg.orientation.w = 1.0

        #clean_msg.linear_acceleration.x = 0.0
        #clean_msg.linear_acceleration.y = 0.0
        #clean_msg.linear_acceleration.z = 9.81

        #clean_msg.angular_velocity.x = 0.0
        #clean_msg.angular_velocity.y = 0.0
        #clean_msg.angular_velocity.z = 0.0

        # TODO: research base_footprint vs base_link in nav files

        self.pub.publish(clean_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuCovarianceInjector()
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