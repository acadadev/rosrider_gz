#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

ground_truth_map.py - gazebo's true pose, in the floor's frame, for rviz.

Gazebo's OdometryPublisher stamps the true pose (/ground_truth/odom) with frame odom, but
it is the gazebo world's pose, and the floors (the mat, the carpet) have tag 0 at the
world origin: the true pose is in the map frame. Drawn as odom, rviz would move it by
map -> odom (the tags' correction of the odometry). This republishes it unchanged but
for the frame: ground_truth/odom -> ground_truth/odom_map, header.frame_id map.
Only for looking at: nothing drives or localizes on it.
'''
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class GroundTruthMap(Node):

    def __init__(self):
        super().__init__('ground_truth_map')
        self.frame = self.declare_parameter('frame_id', 'map').value
        self.pub = self.create_publisher(Odometry, 'ground_truth/odom_map', 10)
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_odom, 10)

    def on_odom(self, msg):
        msg.header.frame_id = self.frame
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthMap()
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
