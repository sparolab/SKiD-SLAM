#!/usr/bin/env python3
"""Odometry replay, ROS 2 side: lio_backend.launch.py of this package (lio_replay.py).

  drive_ros2.py <backend> <input dir> <out dir> [--realtime] [--seconds S]
"""
import argparse
import array
import json
import os
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lio_replay  # noqa: E402


def stamp(t):
    return Time(sec=int(t // lio_replay.NS), nanosec=int(t % lio_replay.NS))


class Ros2Adapter(object):
    def __init__(self, rec, robot, backend):
        rclpy.init()
        self.node = rclpy.create_node('lio_replay_driver')
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.robot = robot
        self.pub_clock = self.node.create_publisher(Clock, '/clock', 10)
        self.pub_imu = self.node.create_publisher(Imu, '/%s/fastlio/imu' % robot, 2000)
        self.pub_cloud = self.node.create_publisher(PointCloud2, '/%s/fastlio/points' % robot, 50)
        self.readers = {'fastlio': (2, 2), 'bievr': (3, 2), 'kissimu': (2, 2)}[backend]   # nodes on the IMU, the cloud
        self.relayed = ['/%s/lio_core/points_timed' % robot] if backend == 'bievr' else []
        self.subs = [self.node.create_subscription(
            Odometry, '/%s/%s' % (robot, t),
            lambda m, f=f: f(m.header.stamp.sec * lio_replay.NS + m.header.stamp.nanosec, m.pose.pose.position,
                             m.pose.pose.orientation), 1000)
            for t, f in (('lio_core/odometry', rec.core), ('fastlio/odometry', rec.final))]
        self.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                       for i, n in enumerate(('x', 'y', 'z', 'intensity'))]

    def launch_command(self, backend, robot, sensor):
        return ['ros2', 'launch', 'skid_exploration', 'lio_backend.launch.py', 'robot:=' + robot, 'backend:=' + backend,
                'sensor:=' + sensor], dict(os.environ)

    def ready(self):
        out = []
        if self.pub_imu.get_subscription_count() < self.readers[0]:
            out.append('imu')
        if self.pub_cloud.get_subscription_count() < self.readers[1]:
            out.append('points')
        # BIEVR-LIO reads the relay's cloud: scans sent before it subscribes are lost to it
        out += [t for t in self.relayed if not self.node.count_subscribers(t)]
        return out + [s.topic_name for s in self.subs if not self.node.count_publishers(s.topic_name)]

    def clock(self, t):
        self.pub_clock.publish(Clock(clock=stamp(t)))

    def imu(self, t, g, a):
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp(t), self.robot + '/velodyne'
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in g)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in a)
        m.orientation.w = 1.0
        self.pub_imu.publish(m)

    def cloud(self, t, pts):
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = stamp(t), self.robot + '/velodyne'
        m.height, m.width, m.point_step, m.row_step, m.is_dense = 1, len(pts), 16, 16 * len(pts), True
        m.fields = self.fields
        m.data = array.array('B', np.ascontiguousarray(pts).tobytes())
        self.pub_cloud.publish(m)

    def spin(self, seconds):
        self.executor.spin_once(timeout_sec=seconds)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('backend', choices=sorted(lio_replay.PROCESS))
    ap.add_argument('input')
    ap.add_argument('out')
    ap.add_argument('--robot', default='robot2')
    ap.add_argument('--sensor', default='avia')
    ap.add_argument('--realtime', action='store_true')
    ap.add_argument('--seconds', type=float)
    a = ap.parse_args()
    rec = lio_replay.Recorder()
    adapter = Ros2Adapter(rec, a.robot, a.backend)
    res = lio_replay.run(adapter, rec, a.backend, a.robot, a.sensor, a.input, a.out, a.realtime, a.seconds)
    print(json.dumps(res))


if __name__ == '__main__':
    main()
