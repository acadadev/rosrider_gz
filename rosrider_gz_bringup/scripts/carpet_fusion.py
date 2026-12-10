#!/usr/bin/env python3
'''
Copyright (c) 2026 Acada Robotics and Can Altineller

carpet_fusion.py - the robot's pose on the carpet: tag fixes and odometry, fused.

Localization only, nothing here drives. Input: carpet_localization's tag fixes
(`pose_topic`, carpet_pose, stamped with the image's time) and odometry (`odom_topic`:
the wheels, an EKF's output or gazebo's true pose). Output: the fused pose on
`fused_pose_topic` (carpet/fused_pose) in the carpet frame map, and map -> odom on /tf.

How: pose = T_mo o odometry, where T_mo (map <- odom) is the correction. Each tag fix is
compared with where odometry put the robot at the image's time (odometry is kept for a
few seconds for this); the pose is pulled fix_alpha of the way to the fix and T_mo set
from that. Fixes more than fix_reject_m off are ignored as outliers, unless
fix_reject_max come in a row (then the robot really is there: taken whole). The first
fix is taken whole. Between fixes odometry carries the pose; for "now" it is pushed on
by the last velocity for up to 0.2 s past the latest odometry.

The class Fusion is that maths alone; carpet_driver.py uses it too (with its own
commanded velocity for the push), so the loop and the fleet fuse the same way.

  ros2 run rosrider_gz_bringup carpet_fusion.py
'''
import collections
import math

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class Fusion:
    '''map <- odom correction from tag fixes, odometry in between. Poses are (x, y, yaw).'''

    def __init__(self, alpha=0.5, reject_m=0.3, reject_max=5, history=200):
        self.alpha, self.reject_m, self.reject_max = alpha, reject_m, reject_max
        self.odom_hist = collections.deque(maxlen=history)    # (t, (x, y, yaw))
        self.T_mo = None
        self.rejects = 0

    def add_odom(self, t, pose):
        self.odom_hist.append((t, pose))

    def odom_at(self, t):
        '''Odometry at time t, interpolated; the oldest or newest outside the history.'''
        h = self.odom_hist
        if not h:
            return None
        if t <= h[0][0]:
            return h[0][1]
        for (t0, a), (t1, b) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
            if t0 <= t <= t1:
                f = (t - t0) / max(t1 - t0, 1e-9)
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                        wrap(a[2] + f * wrap(b[2] - a[2])))
        return h[-1][1]

    def set_pose(self, pose):
        '''Take pose as where the robot is now (e.g. parked, before any tag fix).'''
        self.T_mo = compose(pose, inverse(self.odom_hist[-1][1]))

    def add_fix(self, t, fix):
        '''A tag fix (x, y, yaw) at time t. Returns (accepted, metres off, odometry at t);
        (False, None, None) before any odometry.'''
        od = self.odom_at(t)
        if od is None:
            return False, None, None
        off = None
        if self.T_mo is not None:
            cur = compose(self.T_mo, od)                 # our pose at the fix's time
            off = math.hypot(fix[0] - cur[0], fix[1] - cur[1])
            if off > self.reject_m and self.rejects < self.reject_max:
                self.rejects += 1
                return False, off, od
            a = self.alpha if off <= self.reject_m else 1.0
            fix = (cur[0] + a * (fix[0] - cur[0]), cur[1] + a * (fix[1] - cur[1]),
                   wrap(cur[2] + a * wrap(fix[2] - cur[2])))
        self.rejects = 0
        self.T_mo = compose(fix, inverse(od))
        return True, off, od

    def pose(self, now, v=0.0, w=0.0, max_push=0.2):
        '''Fused pose at time now: correction o latest odometry, pushed on by (v, w).'''
        if self.T_mo is None or not self.odom_hist:
            return None
        t, od = self.odom_hist[-1]
        dt = min(max(now - t, 0.0), max_push)
        od = compose(od, (v * dt * math.cos(w * dt / 2), v * dt * math.sin(w * dt / 2), w * dt))
        return compose(self.T_mo, od)


def map_odom_tf(T_mo, stamp, odom_frame, map_frame='map'):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = map_frame, odom_frame
    t.transform.translation.x, t.transform.translation.y = T_mo[0], T_mo[1]
    t.transform.rotation.z = math.sin(T_mo[2] / 2)
    t.transform.rotation.w = math.cos(T_mo[2] / 2)
    return t


class CarpetFusion(Node):

    def __init__(self):
        super().__init__('carpet_fusion')
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        self.fusion = Fusion(p('fix_alpha', 0.5), p('fix_reject_m', 0.3), p('fix_reject_max', 5))
        self.map_frame = p('frame_id', 'map')
        self.tf_future = p('tf_future_sec', 0.2)          # stamp ahead, like amcl's tolerance
        self.odom_frame, self.odom_stamp, self.twist = 'odom', None, (0.0, 0.0)
        self.tf_pub = TransformBroadcaster(self) if p('publish_tf', True) else None
        self.pose_pub = self.create_publisher(PoseStamped, p('fused_pose_topic', 'carpet/fused_pose'), 10)
        self.create_subscription(Odometry, p('odom_topic', 'odom'), self.on_odom, 50)
        self.create_subscription(PoseWithCovarianceStamped, p('pose_topic', 'carpet_pose'), self.on_fix, 20)
        self.create_timer(1.0 / p('rate_hz', 20.0), self.tick)
        self.get_logger().info(
            f'carpet_fusion: {self.get_parameter("pose_topic").value} + '
            f'{self.get_parameter("odom_topic").value} -> {self.get_parameter("fused_pose_topic").value}'
            + (f', {self.map_frame} -> odom on /tf' if self.tf_pub else ''))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        q = msg.pose.pose
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.odom_frame, self.odom_stamp = msg.header.frame_id or 'odom', t
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.fusion.add_odom(t, (q.position.x, q.position.y, yaw_of(q.orientation)))

    def on_fix(self, msg):
        q = msg.pose.pose
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        ok, off, _ = self.fusion.add_fix(t, (q.position.x, q.position.y, yaw_of(q.orientation)))
        if not ok and off is not None:
            self.get_logger().warn(f'tag fix {off:.2f} m off, ignored', throttle_duration_sec=1.0)

    def tick(self):
        pose = self.fusion.pose(self.now(), *self.twist)
        if pose is None:
            return
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.map_frame
        m.pose.position.x, m.pose.position.y = pose[0], pose[1]
        m.pose.orientation.z, m.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pose_pub.publish(m)
        if self.tf_pub is not None and self.odom_stamp is not None:
            stamp = Time(nanoseconds=int((self.odom_stamp + self.tf_future) * 1e9)).to_msg()
            self.tf_pub.sendTransform(map_odom_tf(self.fusion.T_mo, stamp, self.odom_frame, self.map_frame))


def main(args=None):
    rclpy.init(args=args)
    node = CarpetFusion()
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
