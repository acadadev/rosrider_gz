#!/usr/bin/env python3
"""
ROS 2 Grid-Based Localization Node using AprilTags.

This node calculates the robot's global 2D pose (X, Y, Yaw) relative to a grid
of floor-mounted AprilTags. It dynamically computes the base-to-tag relationships
using the TF2 buffer, with added protections against motion blur, timestamp 
desynchronization, and tag drop-out snapping.
"""

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseStamped
import numpy as np
from scipy.spatial.transform import Rotation as R
from tf2_ros import (
    Buffer, 
    TransformListener, 
    LookupException, 
    ConnectivityException, 
    ExtrapolationException
)

class GridLocalizationNode(Node):

    def __init__(self):
        super().__init__('grid_localization_node')

        # Grid layout settings
        self.declare_parameter('grid_spacing_x', 0.25)
        self.declare_parameter('grid_spacing_y', 0.25)
        self.declare_parameter('grid_rows', 16)
        self.declare_parameter('grid_cols', 4)
        
        # Frame and TF settings
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tag_prefix', 'tag36h11:')
        self.declare_parameter('map_frame', 'odom')
        
        # Performance & Noise filtering
        self.declare_parameter('max_detection_distance', 2.2)
        self.declare_parameter('distance_weight_power', 2.0)
        self.declare_parameter('tilt_threshold_rad', 0.26) # ~15 degrees max tilt
        self.declare_parameter('smoothing_alpha', 0.6)     # EMA filter (0.0 to 1.0)

        # Retrieve parameter values
        self.grid_spacing_x = self.get_parameter('grid_spacing_x').get_parameter_value().double_value
        self.grid_spacing_y = self.get_parameter('grid_spacing_y').get_parameter_value().double_value
        self.grid_rows = self.get_parameter('grid_rows').get_parameter_value().integer_value
        self.grid_cols = self.get_parameter('grid_cols').get_parameter_value().integer_value
        
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.tag_prefix = self.get_parameter('tag_prefix').get_parameter_value().string_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        
        self.max_dist = self.get_parameter('max_detection_distance').get_parameter_value().double_value
        self.weight_power = self.get_parameter('distance_weight_power').get_parameter_value().double_value
        self.tilt_threshold = self.get_parameter('tilt_threshold_rad').get_parameter_value().double_value
        self.alpha = self.get_parameter('smoothing_alpha').get_parameter_value().double_value

        # Smoothing State
        self.last_pose = None

        # --- TF BUFFER & LISTENER ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- SUBSCRIBERS & PUBLISHERS ---
        self.subscription = self.create_subscription(
            TFMessage,
            '/tf',
            self.tf_callback,
            10
        )

        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose_leveled', 10)
        self.get_logger().info(
            f"Grid Localization Node initialized.\n"
            f"  Base frame: {self.base_frame}\n"
            f"  Grid layout: {self.grid_rows} rows x {self.grid_cols} cols\n"
            f"  Filtering tags further than: {self.max_dist}m\n"
            f"  Smoothing alpha: {self.alpha}"
        )

    def get_tag_world_pose(self, tag_id):
        """
        Calculates the real-world X, Y coordinates of a tag based on its ID.
        """
        row = tag_id % self.grid_rows
        col = tag_id // self.grid_rows

        y_world = col * self.grid_spacing_x * -1.0
        x_world = row * self.grid_spacing_y
        z_world = 0.0 
        
        return np.array([x_world, y_world, z_world])

    def tf_callback(self, msg):
        x_estimates = []
        y_estimates = []
        yaw_estimates = []
        weights = []
        latest_stamp = None

        # 1. Discover unique tags present in this TF message batch
        detected_tags = {}
        for transform in msg.transforms:
            frame_id = transform.child_frame_id
            if self.tag_prefix in frame_id:
                try:
                    tag_id = int(frame_id.split(':')[-1])
                    detected_tags[(tag_id, frame_id)] = transform.header.stamp
                except ValueError:
                    continue

        # 2. Process each detected tag using TF2 Buffer
        for (tag_id, tag_frame), stamp in detected_tags.items():
            try:
                # FIX 1: Exact timestamp matching instead of latest available time
                # Convert message stamp to rclpy Time
                tag_time = rclpy.time.Time.from_msg(stamp)
                
                t_msg = self.tf_buffer.lookup_transform(
                    tag_frame,
                    self.base_frame,
                    tag_time, 
                    timeout=rclpy.duration.Duration(seconds=0.05) # Brief wait for TF tree
                )
                
                t = t_msg.transform.translation
                r = t_msg.transform.rotation
                
                t_tag_base = np.array([t.x, t.y, t.z])
                r_tag_base = R.from_quat([r.x, r.y, r.z, r.w])
                
                # 3. Distance Filtering
                distance = np.linalg.norm(t_tag_base)
                if distance > self.max_dist:
                    continue

                # 4. Extract Euler Angles and Check for Motion Blur Tilt
                euler_angles = r_tag_base.as_euler('zyx', degrees=False)
                yaw_only = euler_angles[0]
                pitch = euler_angles[1]
                roll = euler_angles[2]

                # FIX 2: Reject tag if it is significantly tilted off the floor axis
                if abs(pitch) > self.tilt_threshold or abs(roll) > self.tilt_threshold:
                    self.get_logger().debug(f"Tag {tag_id} discarded: tilted ({pitch:.2f}, {roll:.2f} rad)")
                    continue
                
                # 5. Global Position Projection
                tag_world_pos = self.get_tag_world_pose(tag_id)
                t_world_base = tag_world_pos + t_tag_base
                
                x_flat = t_world_base[0]
                y_flat = t_world_base[1]
                
                weight = 1.0 / (distance**self.weight_power + 1e-4)
                
                x_estimates.append(x_flat)
                y_estimates.append(y_flat)
                yaw_estimates.append(yaw_only)
                weights.append(weight)
                
                latest_stamp = stamp

            except (LookupException, ConnectivityException, ExtrapolationException) as e:
                self.get_logger().debug(f"Transform lookup failed for {tag_frame}: {str(e)}")
                continue

        # 6. Weighted Fusion of Multi-tag Detections
        if len(x_estimates) > 0:
            weights_arr = np.array(weights)
            total_weight = np.sum(weights_arr)
            
            avg_x = np.sum(np.array(x_estimates) * weights_arr) / total_weight
            avg_y = np.sum(np.array(y_estimates) * weights_arr) / total_weight
            
            sin_weighted = np.sum(np.sin(yaw_estimates) * weights_arr)
            cos_weighted = np.sum(np.cos(yaw_estimates) * weights_arr)
            avg_yaw = np.arctan2(sin_weighted, cos_weighted)
            
            # FIX 3: Apply Exponential Moving Average (EMA) to smooth drop-outs
            if self.last_pose is None:
                self.last_pose = np.array([avg_x, avg_y, avg_yaw])
            else:
                self.last_pose[0] = self.alpha * avg_x + (1.0 - self.alpha) * self.last_pose[0]
                self.last_pose[1] = self.alpha * avg_y + (1.0 - self.alpha) * self.last_pose[1]
                
                # Shortest-path angular difference to avoid wrap-around jumps
                yaw_diff = (avg_yaw - self.last_pose[2] + np.pi) % (2 * np.pi) - np.pi
                self.last_pose[2] = self.last_pose[2] + (self.alpha * yaw_diff)
                
                # Re-normalize to [-pi, pi]
                self.last_pose[2] = (self.last_pose[2] + np.pi) % (2 * np.pi) - np.pi

            # Reconstruct clean yaw-only orientation quaternion
            r_flat = R.from_euler('z', self.last_pose[2], degrees=False)
            q_flat = r_flat.as_quat()
            
            # 7. Publish Fused Global Pose
            leveled_pose = PoseStamped()
            leveled_pose.header.stamp = latest_stamp
            leveled_pose.header.frame_id = self.map_frame
            
            leveled_pose.pose.position.x = self.last_pose[0]
            leveled_pose.pose.position.y = self.last_pose[1]
            leveled_pose.pose.position.z = 0.0
            
            leveled_pose.pose.orientation.x = q_flat[0]
            leveled_pose.pose.orientation.y = q_flat[1]
            leveled_pose.pose.orientation.z = q_flat[2]
            leveled_pose.pose.orientation.w = q_flat[3]
            
            self.pose_pub.publish(leveled_pose)


def main(args=None):
    rclpy.init(args=args)
    node = GridLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
