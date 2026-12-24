#!/usr/bin/env python3
"""Odometry replay, ROS 1 side: lio_backend.launch of the ROS 1 skid_exploration (lio_replay.py). Needs a roscore.

  drive_ros1.py <backend> <input dir> <out dir> [--realtime] [--seconds S]
"""
import argparse
import json
import os
import sys

import numpy as np
import rosgraph
import rospy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lio_replay  # noqa: E402

LAUNCH = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'envs', 'common',
                                      'ros1', 'skid_exploration', 'launch', 'include', 'lio_backend.launch'))


def stamp(t):
    return rospy.Time(t // lio_replay.NS, t % lio_replay.NS)


class Ros1Adapter(object):
    def __init__(self, rec, robot, backend):
        rospy.set_param('/use_sim_time', True)
        rospy.init_node('lio_replay_driver', disable_signals=True)
        self.robot = robot
        self.pub_clock = rospy.Publisher('/clock', Clock, queue_size=10)
        self.pub_imu = rospy.Publisher('/%s/fastlio/imu' % robot, Imu, queue_size=20000, tcp_nodelay=True)
        self.pub_cloud = rospy.Publisher('/%s/fastlio/points' % robot, PointCloud2, queue_size=200, tcp_nodelay=True)
        self.readers = {'fastlio': (2, 2), 'bievr': (3, 2), 'kissimu': (2, 2)}[backend]   # nodes on the IMU, the cloud
        self.relayed = ['/%s/lio_core/points_timed' % robot] if backend == 'bievr' else []
        self.subs = [rospy.Subscriber('/%s/%s' % (robot, t), Odometry,
                                      lambda m, f=f: f(m.header.stamp.to_nsec(), m.pose.pose.position,
                                                       m.pose.pose.orientation), queue_size=1000, tcp_nodelay=True)
                     for t, f in (('lio_core/odometry', rec.core), ('fastlio/odometry', rec.final))]

    def launch_command(self, backend, robot, sensor):
        return ['roslaunch', LAUNCH, 'robot:=' + robot, 'backend:=' + backend, 'sensor:=' + sensor], dict(os.environ)

    def ready(self):
        out = []
        if self.pub_imu.get_num_connections() < self.readers[0]:
            out.append('imu')
        if self.pub_cloud.get_num_connections() < self.readers[1]:
            out.append('points')
        if self.relayed:   # BIEVR-LIO reads the relay's cloud: scans sent before it subscribes are lost to it
            subscribers = dict(rosgraph.Master('/lio_replay_driver').getSystemState()[1])
            out += [t for t in self.relayed if not subscribers.get(t)]
        return out + [s.name for s in self.subs if not s.get_num_connections()]

    def clock(self, t):
        self.pub_clock.publish(Clock(clock=stamp(t)))

    def imu(self, t, g, a):
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp(t), self.robot + '/velodyne'
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = g
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a
        m.orientation.w = 1.0
        self.pub_imu.publish(m)

    def cloud(self, t, pts):
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = stamp(t), self.robot + '/velodyne'
        m.height, m.width, m.point_step, m.row_step, m.is_dense = 1, len(pts), 16, 16 * len(pts), True
        m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        m.data = np.ascontiguousarray(pts).tobytes()
        self.pub_cloud.publish(m)

    @staticmethod
    def spin(seconds):
        lio_replay.time.sleep(seconds)   # rospy runs the callbacks on its own threads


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
    adapter = Ros1Adapter(rec, a.robot, a.backend)
    res = lio_replay.run(adapter, rec, a.backend, a.robot, a.sensor, a.input, a.out, a.realtime, a.seconds)
    print(json.dumps(res))


if __name__ == '__main__':
    main()
