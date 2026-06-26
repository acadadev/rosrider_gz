#!/usr/bin/env python3
"""
ROS 2 Continuous Grid-Based Navigation Node.

This node implements a continuous navigation loop to guide the robot
between waypoints. It continuously calculates distance and heading errors,
publishing smooth cmd_vel adjustments at 10Hz based on real-time AprilTag odometry.

Turn behavior uses a trapezoidal angular velocity profile driven by /odom feedback:
  - Ramps angular speed up from min to max_turn_speed over the first half of the turn
  - Computes a braking distance (omega^2 / 2*alpha) and decelerates into the target heading
  - Blends a small linear speed (~0.05 m/s) for a tight arc rather than pure in-place rotation

Includes an autonomous recovery behavior: if localization is lost for 3 seconds,
the robot stops and performs a search rotation to re-acquire the grid.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
from scipy.spatial.transform import Rotation as R


class GridNavigationNode(Node):

    def __init__(self):
        super().__init__('grid_navigation_node')

        # Motion limits & Dynamics
        self.declare_parameter('max_linear_speed', 0.25)  # m/s
        self.declare_parameter('linear_acceleration', 0.2)  # m/s^2 (Smooth ramp-up)
        self.declare_parameter('max_angular_speed', 0.785)  # rad/s
        self.declare_parameter('recovery_angular_speed', 0.785)  # rad/s (Separate speed for searching)

        self.declare_parameter('k_p_yaw', 2.4)    # Proportional gain for straight-line steering correction
        self.declare_parameter('k_linear', 0.8)   # Gain for distance-based speed cap
        self.declare_parameter('xy_tolerance', 0.12)  # Target arrival tolerance (meters)
        self.declare_parameter('min_angular_speed', 0.001)
        self.declare_parameter('localization_timeout', 3.0)  # Single source of truth for pose timeout

        # Turn profile parameters
        self.declare_parameter('turn_trigger_angle', 0.785)   # rad — yaw error to enter TURNING (~45°)
        self.declare_parameter('turn_exit_angle', 0.05)       # rad — yaw error to exit TURNING (~3°)
        self.declare_parameter('max_turn_speed', 1.2)         # rad/s — peak angular speed during turn
        self.declare_parameter('turn_angular_accel', 1.0)     # rad/s^2 — ramp rate up and down
        self.declare_parameter('turn_linear_speed', 0.05)     # m/s — small forward speed during arc

        self.max_linear = self.get_parameter('max_linear_speed').get_parameter_value().double_value
        self.linear_accel = self.get_parameter('linear_acceleration').get_parameter_value().double_value
        self.max_angular = self.get_parameter('max_angular_speed').get_parameter_value().double_value
        self.recovery_angular_speed = self.get_parameter('recovery_angular_speed').get_parameter_value().double_value
        self.k_p_yaw = self.get_parameter('k_p_yaw').get_parameter_value().double_value
        self.k_linear = self.get_parameter('k_linear').get_parameter_value().double_value
        self.xy_tol = self.get_parameter('xy_tolerance').get_parameter_value().double_value
        self.min_angular_speed = self.get_parameter('min_angular_speed').get_parameter_value().double_value
        self.localization_timeout = self.get_parameter('localization_timeout').get_parameter_value().double_value
        self.turn_trigger_angle = self.get_parameter('turn_trigger_angle').get_parameter_value().double_value
        self.turn_exit_angle = self.get_parameter('turn_exit_angle').get_parameter_value().double_value
        self.max_turn_speed = self.get_parameter('max_turn_speed').get_parameter_value().double_value
        self.turn_angular_accel = self.get_parameter('turn_angular_accel').get_parameter_value().double_value
        self.turn_linear_speed = self.get_parameter('turn_linear_speed').get_parameter_value().double_value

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
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.current_pose = None
        self.last_pose_time = None
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0   # Actual angular velocity from odom

        # States: 'NAVIGATING', 'TURNING', 'SEARCHING'
        self.state = 'NAVIGATING'

        # Turn profile state
        self.turn_direction = 0        # +1 or -1
        self.turn_target_yaw = None    # Desired heading at turn entry
        self.current_turn_speed = 0.0  # Commanded angular speed magnitude (trapezoid profile)

        # Control loop runs at 10Hz
        self.dt = 0.1
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Continuous Navigation Node Initialized.")

    def pose_callback(self, msg):
        self.current_pose = msg
        self.last_pose_time = self.get_clock().now()

    def odom_callback(self, msg):
        self.current_angular_z = msg.twist.twist.angular.z

    def normalize_angle(self, angle):
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle

    def is_localization_lost(self):
        """Single time-based check — one mechanism, no counter."""
        if self.current_pose is None or self.last_pose_time is None:
            return True
        elapsed = (self.get_clock().now() - self.last_pose_time).nanoseconds / 1e9
        return elapsed > self.localization_timeout

    def get_yaw_from_pose(self, pose):
        q = pose.orientation
        rot = R.from_quat([q.x, q.y, q.z, q.w])
        return rot.as_euler('zyx', degrees=False)[0]

    def compute_braking_distance(self):
        """Remaining angle (rad) needed to decelerate from current speed to min_angular_speed.
        Uses kinematics: omega^2 / (2 * alpha), floored so we always finish the turn."""
        omega = abs(self.current_turn_speed)
        omega_min = self.min_angular_speed
        if omega <= omega_min:
            return 0.0
        return (omega ** 2 - omega_min ** 2) / (2.0 * self.turn_angular_accel)

    def control_loop(self):

        # ── HEALTH CHECK & RECOVERY TRIGGER ──────────────────────────────────
        if self.is_localization_lost():
            if self.state != 'SEARCHING':
                self.get_logger().warning("Lost localization! Initiating search rotation.")
                self.stop_robot()
                self.state = 'SEARCHING'
        else:
            if self.state == 'SEARCHING':
                self.get_logger().info("Localization recovered! Resuming navigation.")
                self.state = 'NAVIGATING'

        # ── SEARCHING ────────────────────────────────────────────────────────
        if self.state == 'SEARCHING':
            cmd = Twist()
            cmd.angular.z = self.recovery_angular_speed
            self.current_linear_x = 0.0
            self.current_turn_speed = 0.0
            self.cmd_pub.publish(cmd)
            return

        # ── SHARED POSE EXTRACTION ────────────────────────────────────────────
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y
        ryaw = self.get_yaw_from_pose(self.current_pose.pose)

        target = self.waypoints[self.current_wp_idx]
        dx = target[0] - rx
        dy = target[1] - ry
        distance = np.hypot(dx, dy)
        desired_yaw = np.arctan2(dy, dx)
        yaw_error = self.normalize_angle(desired_yaw - ryaw)

        # Waypoint arrival check
        if distance < self.xy_tol:
            self.get_logger().info(f"Waypoint {self.current_wp_idx} reached within {distance:.3f}m!")
            self.current_wp_idx = (self.current_wp_idx + 1) % len(self.waypoints)
            self.current_linear_x = 0.0
            return

        # ── TURNING STATE ENTRY ───────────────────────────────────────────────
        if self.state == 'NAVIGATING' and abs(yaw_error) > self.turn_trigger_angle:
            self.get_logger().info(
                f"Entering TURNING: yaw_error={np.degrees(yaw_error):.1f}°, "
                f"target_yaw={np.degrees(desired_yaw):.1f}°"
            )
            self.state = 'TURNING'
            self.turn_direction = int(np.sign(yaw_error))
            self.turn_target_yaw = desired_yaw
            self.current_turn_speed = self.min_angular_speed  # Start from min, not zero
            self.current_linear_x = 0.0

        # ── TURNING BEHAVIOR ──────────────────────────────────────────────────
        if self.state == 'TURNING':
            # Recompute yaw_error against the locked target heading
            yaw_error = self.normalize_angle(self.turn_target_yaw - ryaw)
            remaining = abs(yaw_error)

            # Exit condition
            if remaining < self.turn_exit_angle:
                self.get_logger().info("Turn complete. Resuming NAVIGATING.")
                self.state = 'NAVIGATING'
                self.current_turn_speed = 0.0
                self.current_linear_x = 0.0
                return

            # Trapezoidal profile: ramp up unless braking distance says decelerate
            braking_dist = self.compute_braking_distance()

            if remaining <= braking_dist:
                # Deceleration phase
                self.current_turn_speed -= self.turn_angular_accel * self.dt
                self.current_turn_speed = max(self.current_turn_speed, self.min_angular_speed)
            else:
                # Acceleration phase
                self.current_turn_speed += self.turn_angular_accel * self.dt
                self.current_turn_speed = min(self.current_turn_speed, self.max_turn_speed)

            cmd = Twist()
            cmd.angular.z = self.turn_direction * self.current_turn_speed
            # Tiny linear speed for arc effect; scales down near turn completion
            arc_fraction = min(1.0, remaining / self.turn_trigger_angle)
            cmd.linear.x = self.turn_linear_speed * arc_fraction
            self.cmd_pub.publish(cmd)
            return

        # ── NAVIGATING BEHAVIOR ───────────────────────────────────────────────
        cmd = Twist()
        angular_correction = self.k_p_yaw * yaw_error

        if abs(yaw_error) > 0.05:
            sign = np.sign(angular_correction)
            angular_correction = sign * max(abs(angular_correction), self.min_angular_speed)
        else:
            angular_correction = 0.0

        cmd.angular.z = np.clip(angular_correction, -self.max_angular, self.max_angular)

        # Distance-based speed cap: decelerates smoothly into waypoint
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