#!/usr/bin/env python3
"""
ROS 2 Continuous Grid-Based Navigation Node.

This node implements a continuous navigation loop to guide the robot
between waypoints. It continuously calculates distance and heading errors,
publishing smooth cmd_vel adjustments at 10Hz based on real-time AprilTag odometry.

Includes an autonomous recovery behavior: if localization is lost for 3 seconds,
the robot stops and performs a search rotation to re-acquire the grid.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
from scipy.spatial.transform import Rotation as R


class GridNavigationNode(Node):

    def __init__(self):
        super().__init__('grid_navigation_node')

        # Motion limits & Dynamics
        self.declare_parameter('max_linear_speed', 0.25)  # m/s
        self.declare_parameter('linear_acceleration', 0.1)  # m/s^2 (Smooth ramp-up)
        self.declare_parameter('max_angular_speed', 0.392)  # rad/s
        self.declare_parameter('recovery_angular_speed', 0.392)  # rad/s (Separate speed for searching)

        self.declare_parameter('k_p_yaw', 1.2)    # Proportional gain for steering
        self.declare_parameter('k_linear', 0.8)   # FIX 2: Gain for distance-based speed cap
        self.declare_parameter('xy_tolerance', 0.12)  # Target arrival tolerance (meters)
        self.declare_parameter('min_angular_speed', 0.1)
        self.declare_parameter('localization_timeout', 3.0)  # FIX 1: Single source of truth

        self.max_linear = self.get_parameter('max_linear_speed').get_parameter_value().double_value
        self.linear_accel = self.get_parameter('linear_acceleration').get_parameter_value().double_value
        self.max_angular = self.get_parameter('max_angular_speed').get_parameter_value().double_value
        self.recovery_angular_speed = self.get_parameter('recovery_angular_speed').get_parameter_value().double_value
        self.k_p_yaw = self.get_parameter('k_p_yaw').get_parameter_value().double_value
        self.k_linear = self.get_parameter('k_linear').get_parameter_value().double_value
        self.xy_tol = self.get_parameter('xy_tolerance').get_parameter_value().double_value
        self.min_angular_speed = self.get_parameter('min_angular_speed').get_parameter_value().double_value
        self.localization_timeout = self.get_parameter('localization_timeout').get_parameter_value().double_value

        self.waypoints = [
            np.array([3.5, -0.125]),
            np.array([3.5, -0.625]),
            np.array([0.5, -0.625]),
            np.array([0.5, -0.125])
        ]
        self.current_wp_idx = 0

        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/robot_pose_leveled',
            self.pose_callback,
            10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.current_pose = None
        self.last_pose_time = None
        self.current_linear_x = 0.0

        # States: 'NAVIGATING', 'SEARCHING'
        self.state = 'NAVIGATING'

        # Control loop runs at 10Hz
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Continuous Navigation Node Initialized.")

    def pose_callback(self, msg):
        self.current_pose = msg
        self.last_pose_time = self.get_clock().now()

    def normalize_angle(self, angle):
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle

    def is_localization_lost(self):
        """FIX 1: Single time-based check replaces dual counter+time mechanism."""
        if self.current_pose is None or self.last_pose_time is None:
            return True
        elapsed = (self.get_clock().now() - self.last_pose_time).nanoseconds / 1e9
        return elapsed > self.localization_timeout

    def control_loop(self):
        # HEALTH CHECK & RECOVERY TRIGGER
        if self.is_localization_lost():
            if self.state != 'SEARCHING':
                self.get_logger().warning("Lost localization! Initiating search rotation.")
                self.stop_robot()  # FIX 6: Ensure full stop before spinning
                self.state = 'SEARCHING'
        else:
            # We have a valid, fresh pose
            if self.state == 'SEARCHING':
                self.get_logger().info("Localization recovered! Resuming navigation.")
                self.state = 'NAVIGATING'

        # SEARCHING BEHAVIOR
        if self.state == 'SEARCHING':
            cmd = Twist()
            cmd.angular.z = self.recovery_angular_speed
            self.current_linear_x = 0.0  # Reset linear momentum
            self.cmd_pub.publish(cmd)
            return

        # CONTINUOUS NAVIGATION BEHAVIOR
        # Extract 2D robot coordinates and yaw orientation
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y

        q = self.current_pose.pose.orientation
        rot = R.from_quat([q.x, q.y, q.z, q.w])
        ryaw = rot.as_euler('zyx', degrees=False)[0]

        # Calculate distance to current target
        target = self.waypoints[self.current_wp_idx]
        dx = target[0] - rx
        dy = target[1] - ry
        distance = np.hypot(dx, dy)

        # Waypoint arrival check
        if distance < self.xy_tol:
            self.get_logger().info(f"Waypoint {self.current_wp_idx} reached within {distance:.3f}m!")
            self.current_wp_idx = (self.current_wp_idx + 1) % len(self.waypoints)
            return  # Will calculate new target on next loop iteration

        # Compute targeted bearing and heading error
        desired_yaw = np.arctan2(dy, dx)
        yaw_error = self.normalize_angle(desired_yaw - ryaw)

        cmd = Twist()
        angular_correction = self.k_p_yaw * yaw_error

        if abs(yaw_error) > 0.05:
            sign = np.sign(angular_correction)
            angular_correction = sign * max(abs(angular_correction), self.min_angular_speed)
        else:
            angular_correction = 0.0

        cmd.angular.z = np.clip(angular_correction, -self.max_angular, self.max_angular)

        if abs(yaw_error) > 1.178:
            self.current_linear_x = 0.0
            cmd.linear.x = 0.0
        else:
            # FIX 2: Ramp up with acceleration, but cap speed by proximity to waypoint.
            # This produces a natural deceleration curve as the robot approaches the target.
            distance_speed_cap = self.k_linear * distance
            target_speed = min(self.max_linear, distance_speed_cap)

            self.current_linear_x += self.linear_accel * self.dt
            if self.current_linear_x > target_speed:
                self.current_linear_x = target_speed
            cmd.linear.x = self.current_linear_x

        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        self.current_linear_x = 0.0
        stop_cmd = Twist()
        self.cmd_pub.publish(stop_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GridNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()