#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
import copy


class FixPMatrixNode(Node):
    def __init__(self):

        super().__init__('fix_p_matrix')
        self.get_logger().info("Starting Unified Gazebo Fisheye Camera Correction Node (Dual-Channel)")

        # Single subscription to the raw, uncalibrated Gazebo camera info stream
        self.subscription = self.create_subscription(
            CameraInfo,
            '/camera/camera_info_gz',
            self.listener_callback,
            10
        )

        # Channel 1: Read by image_proc's rectify_node to perform the flattening
        self.raw_publisher = self.create_publisher(
            CameraInfo,
            '/camera/camera_info',
            10
        )

        # Channel 2: Read directly by the apriltag node at the root path it expects
        self.rect_publisher = self.create_publisher(
            CameraInfo,
            '/camera_info',
            10
        )

    def listener_callback(self, msg):
        # Base zoom factor used to prevent image_proc from cropping the 160-deg FOV edges
        f_rectified = 160.0 # TODO: dont forget to unroll

        # CHANNEL A: FISHEYE PARAMETERS FOR IMAGE_PROC
        # We must use a deepcopy so modifying the second message won't corrupt this one
        raw_msg = copy.deepcopy(msg)

        raw_msg.distortion_model = "equidistant"
        raw_msg.d = [0.039128, -0.077582, 0.046125, -0.008583]
        raw_msg.k = [
            226.811819, 0.0, 320.0,
            0.0, 226.715834, 240.0,
            0.0, 0.0, 1.0
        ]
        raw_msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]
        raw_msg.p = [
            f_rectified, 0.0, 320.0, 0.0,
            0.0, f_rectified, 240.0, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.raw_publisher.publish(raw_msg)

        # CHANNEL B: VIRTUAL PINHOLE PARAMETERS FOR APRILTAG
        rect_msg = copy.deepcopy(msg)

        rect_msg.distortion_model = "plumb_bob"
        rect_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        rect_msg.k = [
            f_rectified, 0.0, 320.0,
            0.0, f_rectified, 240.0,
            0.0, 0.0, 1.0
        ]
        rect_msg.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]
        rect_msg.p = [
            f_rectified, 0.0, 320.0, 0.0,
            0.0, f_rectified, 240.0, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.rect_publisher.publish(rect_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FixPMatrixNode()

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