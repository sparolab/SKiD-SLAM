#!/usr/bin/env python3
"""BIEVR-LIO (SKID_R2_LIO_BACKEND=bievr) <-> the streams every odometry backend shares with the lio_odom_adapter (rclpy).

rclpy twin of the node in exploration/ros1/skid_exploration/scripts/odometry/bievr_odom_relay.py. The logic (class
BievrRelay: the start check and the poses relative to the first pose; timed_cloud: the zero per-point time field) is
the ROS 1 package's ROS-free module, installed as skid_exploration.bievr_odom_relay; its docstring describes the interface, the
EVENT lines and the exit code 3 of a failed start.
Parameters (as ROS 1): robot, points_topic, timed_points_topic, imu_topic, input_topic, output_topic, window_s,
standstill_gyro_std, standstill_acc_std, standstill_acc_norm_tol, gravity, max_gravity_mismatch_deg, init_timeout_s,
stamp_snap_s, pose_gap_scans.
Different from ROS 1: one thread (rospy: one per subscriber). BIEVR-LIO's pose topic is latched in ROS 1 and
transient_local in ROS 2, and it is advertised with the first pose: this subscription is transient_local too, or the
first pose would be lost (exploration/ros2/QOS.md, rule L).
"""
import sys
from array import array

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, PointCloud2, PointField

from skid_exploration.bievr_odom_relay import BievrRelay, describe, timed_cloud

NS = 1000000000


def to_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


class BievrOdomRelay(Node):
    def __init__(self):
        super().__init__('bievr_odom_relay')

        def P(name, default):
            return self.declare_parameter(name, default).value
        self.robot = robot = P('robot', '')
        if not robot:
            raise ValueError('bievr_odom_relay: the parameter robot is required')
        self.core = BievrRelay(P('window_s', 0.2), P('standstill_gyro_std', 0.05), P('standstill_acc_std', 1.5),
                               P('standstill_acc_norm_tol', 0.3), P('gravity', 9.8), P('max_gravity_mismatch_deg', 1.0),
                               init_timeout_s=P('init_timeout_s', 5.0), stamp_snap_s=P('stamp_snap_s', 1e-3))
        self.gap_scans = P('pose_gap_scans', 20)
        self.reported = False
        self.exit_code = None  # set by a failed start: main ends the process with it
        self.pub = self.create_publisher(Odometry, P('output_topic', '/%s/lio_core/odometry' % robot), 50)
        self.cloud_pub = self.create_publisher(PointCloud2,
                                               P('timed_points_topic', '/%s/lio_core/points_timed' % robot), 50)
        self.create_subscription(Imu, P('imu_topic', '/%s/fastlio/imu' % robot), self.on_imu, 2000)
        self.create_subscription(Odometry, P('input_topic', '/%s/lio_core/bievr_lio/odom' % robot), self.on_odom,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PointCloud2, P('points_topic', '/%s/fastlio/points' % robot), self.on_cloud, 50)

    def fail(self, event, text):
        self.get_logger().fatal('bievr_odom_relay %s: EVENT %s %s; ending the run.' % (self.robot, event, text))
        self.exit_code = 3

    def publish(self, poses):
        core = self.core
        if core.state != 'waiting' and not self.reported:
            self.reported = True
            if core.state == 'ok':
                self.get_logger().info('bievr_odom_relay %s: EVENT bievr_init_ok at %s' % (self.robot,
                                                                                       describe(core.check)))
            elif core.check['reason'] == 'no_pose':
                self.fail('bievr_init_timeout', '(%s)' % describe(core.check))
                return
            else:
                self.fail('bievr_init_not_standstill', '(%s) at %s. BIEVR-LIO takes its biases and start attitude from '
                          'this window' % (core.check['reason'], describe(core.check)))
                return
        for t, P, Q in poses:
            o = Odometry()
            o.header.stamp = Time(sec=t // NS, nanosec=t % NS)
            o.header.frame_id = 'camera_init'
            o.child_frame_id = 'body'
            p, q = o.pose.pose.position, o.pose.pose.orientation
            p.x, p.y, p.z = (float(v) for v in P)
            q.x, q.y, q.z, q.w = (float(v) for v in Q)
            self.pub.publish(o)

    def on_cloud(self, m):
        timed = timed_cloud([(f.name, f.offset, f.datatype, f.count) for f in m.fields], m.point_step, m.data)
        if timed is not None:
            fields, step, data = timed
            m.fields = [PointField(name=n, offset=o, datatype=d, count=c) for n, o, d, c in fields]
            m.point_step, m.row_step, m.data = step, step * m.width, array('B', data)
        if not self.core.add_scan(to_ns(m.header.stamp)):
            self.publish([])
            return
        self.cloud_pub.publish(m)
        waiting = self.core.scans_waiting()
        if waiting >= self.gap_scans:
            self.get_logger().warning('bievr_odom_relay %s: EVENT bievr_pose_gap %d gated scans without a pose '
                                      '(counts %s)' % (self.robot, waiting, self.core.counts),
                                      throttle_duration_sec=10.0)

    def on_imu(self, m):
        if self.core.state != 'waiting':  # ROS 1 unsubscribes here; the start check is the IMU's only use
            return
        g, a = m.angular_velocity, m.linear_acceleration
        self.publish(self.core.add_imu(to_ns(m.header.stamp), (g.x, g.y, g.z), (a.x, a.y, a.z)))

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.publish(self.core.add_pose(to_ns(m.header.stamp), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))


def main():
    rclpy.init()
    node = BievrOdomRelay()
    executor = SingleThreadedExecutor()   # one executor for good: rclpy.spin_once(node) adds and removes the node each time
    executor.add_node(node)
    try:
        while rclpy.ok() and node.exit_code is None:
            executor.spin_once()
        if node.exit_code is None:
            node.get_logger().info('bievr_odom_relay %s: %s' % (node.robot, node.core.counts))
    except (KeyboardInterrupt, ExternalShutdownException):
        print('bievr_odom_relay %s: %s' % (node.robot, node.core.counts), flush=True)
    sys.exit(node.exit_code or 0)


if __name__ == '__main__':
    main()
