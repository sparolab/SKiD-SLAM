#!/usr/bin/env python3
"""Estimated LiDAR(-inertial) odometry -> /<robot>/fastlio/odometry and /<robot>/fastlio/gravity (rclpy).

rclpy twin of the node in exploration/ros1/skid_exploration/scripts/odometry/lio_odom_adapter.py. The logic (class
OdomAdapter: gravity from the gated still IMU, exact scan stamps, body twist, the optional re-level) is the ROS 1
package's ROS-free module, installed as skid_exploration.lio_odom_adapter; its docstring describes the interface.
Parameters (as ROS 1): robot, input_odometry_topic, imu_topic, points_topic, odometry_topic, gravity_topic,
gravity_samples (200), stamp_snap_s (1e-3), relevel_tau_s (0 = off), relevel_status_log.
Different from ROS 1: one thread (rospy: one per subscriber); the scan stamps are read from the deserialized cloud.
"""
import json
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2

from skid_exploration.lio_odom_adapter import OdomAdapter

NS = 1000000000


def to_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


class LioOdomAdapter(Node):
    def __init__(self):
        super().__init__('lio_odom_adapter')
        P = self.declare_parameter
        self.robot = robot = P('robot', '').value
        if not robot:
            raise ValueError('lio_odom_adapter: the parameter robot is required')
        tau = float(P('relevel_tau_s', 0.0).value)
        self.core = OdomAdapter(P('gravity_samples', 200).value, P('stamp_snap_s', 1e-3).value, relevel_tau_s=tau)
        self.tau = tau
        path = P('relevel_status_log', '').value if tau else ''
        self.status_file = open(path, 'a') if path else None
        self.status_next_ns = None
        self.status_wall_s = 0.0
        self.published = 0
        self.pub = self.create_publisher(Odometry, P('odometry_topic', '/%s/fastlio/odometry' % robot).value, 20)
        self.gpub = self.create_publisher(Vector3Stamped, P('gravity_topic', '/%s/fastlio/gravity' % robot).value, 20)
        self.create_subscription(Imu, P('imu_topic', '/%s/fastlio/imu' % robot).value, self.on_imu, 400)
        self.create_subscription(PointCloud2, P('points_topic', '/%s/fastlio/points' % robot).value, self.on_scan, 20)
        topic = P('input_odometry_topic', '').value
        if not topic:
            raise ValueError('lio_odom_adapter: the parameter input_odometry_topic is required')
        self.create_subscription(Odometry, topic, self.on_odom, 50)

    def on_imu(self, m):
        if self.core.gravity is not None and self.core.relevel is None:  # ROS 1 unsubscribes once gravity is fixed
            return
        a = m.linear_acceleration
        if self.core.add_imu((a.x, a.y, a.z), to_ns(m.header.stamp)):
            self.get_logger().info('lio_odom_adapter %s: gravity %s m/s^2 from %d still IMU samples' % (
                self.robot, np.round(self.core.gravity, 4), len(self.core.acc)))
            if self.core.relevel is not None:
                self.get_logger().info('lio_odom_adapter %s: re-level on, tau %.1f s' % (self.robot, self.tau))

    def on_scan(self, m):
        self.core.add_scan_stamp(to_ns(m.header.stamp))

    def log_relevel(self, stamp_ns, wall_s):
        self.status_wall_s += wall_s
        if self.status_file is None or (self.status_next_ns is not None and stamp_ns < self.status_next_ns):
            return
        self.status_next_ns = stamp_ns + 10 * NS
        row = dict(t=stamp_ns * 1e-9, robot=self.robot, **self.core.relevel.status())
        row['ms_per_pose'] = 1e3 * self.status_wall_s / max(self.core.relevel.poses, 1)
        self.status_file.write(json.dumps(row) + '\n')
        self.status_file.flush()

    def on_odom(self, m):
        core, log = self.core, self.get_logger()
        p, q = m.pose.pose.position, m.pose.pose.orientation
        started = time.perf_counter()
        out = core.add_pose(to_ns(m.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if out is not None and core.relevel is not None:
            self.log_relevel(out['stamp_ns'], time.perf_counter() - started)
        if out is None:
            if core.reason == 'no_gravity':
                log.warning('lio_odom_adapter %s: odometry before the IMU gravity is fixed; holding' % self.robot,
                            throttle_duration_sec=5.0)
            elif core.reason == 'non_finite':
                log.warning('lio_odom_adapter %s: non-finite odometry dropped' % self.robot, throttle_duration_sec=2.0)
            return  # stamp_not_increasing: repeated or regressed stamp, dropped
        if core.unmatched and core.unmatched % 50 == 1:
            log.warning('lio_odom_adapter %s: %d odometry stamps with no gated scan within %.4f s (passed unchanged)' % (
                self.robot, core.unmatched, core.snap_ns * 1e-9))
        o = Odometry()
        o.header.stamp = Time(sec=out['stamp_ns'] // NS, nanosec=out['stamp_ns'] % NS)
        o.header.frame_id = 'camera_init'
        o.child_frame_id = 'body'
        pose, twist = o.pose.pose, o.twist.twist
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in out['position'])
        (pose.orientation.x, pose.orientation.y, pose.orientation.z,
         pose.orientation.w) = (float(v) for v in out['quaternion'])
        twist.linear.x, twist.linear.y, twist.linear.z = (float(v) for v in out['linear'])
        twist.angular.x, twist.angular.y, twist.angular.z = (float(v) for v in out['angular'])
        g = Vector3Stamped()
        g.header = o.header
        g.vector.x, g.vector.y, g.vector.z = (float(v) for v in out['gravity'])
        self.gpub.publish(g)
        self.pub.publish(o)  # gravity first: the contract wants it before the first odometry
        self.published += 1
        if self.published % 100 == 1:
            self.log_stats()

    def log_stats(self):
        self.get_logger().info('lio_odom_adapter %s: published %d, stamps snapped %d, unmatched %d' % (
            self.robot, self.published, self.core.snapped, self.core.unmatched))


def main():
    rclpy.init()
    node = LioOdomAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
