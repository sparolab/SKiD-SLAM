#!/usr/bin/env python3
"""coop_node A/B replay, ROS 1 side: the three ROS 1 coop_nodes (the reference) on a stored run's timeline.

The same timeline and steps as drive_ros2.py (replay_core.py); run it in a ROS 1 Noetic environment with the ROS 1
skid_coop built, a roscore running and /use_sim_time set to true.

  drive_ros1.py <run dir> <t0> <t1> <out dir> --coop-node <path of the ROS 1 coop_node> [--config-dir DIR]
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import rospy
from geometry_msgs.msg import Transform, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState
from std_msgs.msg import Bool, UInt8MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_core  # noqa: E402
from coop_timeline import NS  # noqa: E402
from skid_coop import coop_logic as C  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'envs', 'common', 'ros1', 'skid_hardware',
                                              'config', 'coop'))


def stamp(t_ns):
    return rospy.Time(int(t_ns // NS), int(t_ns % NS))


def cloud(points, frame, t_ns):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp(t_ns)
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
    msg.is_bigendian, msg.is_dense = False, True
    msg.point_step, msg.row_step = 16, 16 * len(points)
    msg.data = np.ascontiguousarray(points, dtype='<f4').tobytes()
    return msg


def transform_of(T):
    t = Transform()
    q = C.quaternion_of(np.asarray(T)[:3, :3])
    t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = (float(v) for v in q)
    t.translation.x, t.translation.y, t.translation.z = (float(v) for v in np.asarray(T)[:3, 3])
    return t


class Ros1Adapter(object):
    def __init__(self, config_dir, coop_node):
        rospy.init_node('coop_replay_driver', disable_signals=True)
        self.config_dir, self.exe = config_dir, coop_node
        self.clock = rospy.Publisher('/clock', Clock, queue_size=10, latch=True)
        self.pubs = {}
        self.link_in = []
        self.subs = []
        for r in replay_core.ROBOTS:
            for name in replay_core.LINK_NAMES:
                self.subs.append(rospy.Subscriber('/%s/skid/out/%s' % (r, name), UInt8MultiArray,
                                                  lambda m, a: self.link_in.append((a[0], a[1], bytes(m.data))),
                                                  (r, name), queue_size=200))

    def pub(self, cls, topic, depth=200):
        if topic not in self.pubs:
            self.pubs[topic] = rospy.Publisher(topic, cls, queue_size=depth)
        return self.pubs[topic]

    def prepare(self, table):
        classes = {'cloud': PointCloud2, 'odom': Odometry, 'tf': TransformStamped, 'merge': CommergeMapMergeState, 'bool': Bool, 'bytes': UInt8MultiArray}
        for topic, kind, depth in table:
            self.pub(classes[kind], topic, depth)

    def matched(self, topic):
        return self.pubs[topic].get_num_connections()

    def node_command(self, robot, params, log_dir):
        argv = [self.exe, '__name:=coop_node', '__ns:=/' + robot, '_config_dir:=' + self.config_dir,
                '_log_dir:=' + log_dir]
        for k, v in params.items():
            if k == 'test_replace_mate_map':
                continue  # the ROS 2 node's test-only switch: the ROS 1 node of 388f144 always replaces
            if isinstance(v, bool):
                v = 'true' if v else 'false'
            argv.append('_%s:=%s' % (k, v))
        return argv

    def set_clock(self, t_ns):
        self.clock.publish(Clock(clock=stamp(t_ns)))

    def spin(self, seconds):
        time.sleep(seconds)  # rospy runs the callbacks in its own threads

    def take_link(self):
        out, self.link_in = self.link_in, []
        return out

    def give_link(self, dst, src, name, payload):
        self.pub(UInt8MultiArray, '/%s/skid/link/%s/%s' % (dst, src, name), 50).publish(
            UInt8MultiArray(data=list(payload)))

    def publish(self, m, t_ns):
        kind, r = m[0], m[1]
        p = '/%s/' % r
        if kind == 'known':
            self.pub(PointCloud2, p + 'gbplanner/coop/known').publish(cloud(m[2], '%s/map' % r, t_ns))
        elif kind == 'team_known':
            self.pub(PointCloud2, p + 'gbplanner/coop/team_known').publish(cloud(m[3], m[2], t_ns))
        elif kind == 'odom':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = m[2]
            o.pose.pose.orientation.w = 1.0
            self.pub(Odometry, p + 'gbplanner/odometry', 20).publish(o)
        elif kind == 'self':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.pose.pose.orientation.w = 1.0
            o.twist.twist.linear.x = float(m[2])
            self.pub(Odometry, p + 'gbplanner/coop/self', 5).publish(o)
        elif kind == 'mate_self':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % m[2]
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = m[3]
            o.pose.pose.orientation.w = 1.0
            self.pub(Odometry, p + 'skid/link/%s/coop_self' % m[2], 20).publish(o)
        elif kind == 'mate':
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t_ns), m[2], m[3]
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(v) for v in m[4])
            o.pose.pose.orientation.w = 1.0
            o.twist.twist.linear.x = float(m[5])
            self.pub(Odometry, p + 'gbplanner/coop/mate', 20).publish(o)
        elif kind == 'mate_frame':
            o = TransformStamped()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t_ns), m[2], m[3]
            o.transform = transform_of(m[4])
            self.pub(TransformStamped, p + 'gbplanner/coop/mate_frame', 20).publish(o)
        elif kind == 'merge':
            o = CommergeMapMergeState()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.anchor_robot = r
            o.aligned_robots = list(m[2])
            o.local_map_frames = ['%s/map' % a for a in m[2]]
            o.transforms_common_from_local = [transform_of(T) for T in m[3]]
            o.accepted_alignment_count = int(m[4])
            self.pub(CommergeMapMergeState, p + 'skid/map_merge/state', 5).publish(o)
        elif kind == 'bool':
            self.pub(Bool, p + m[2], 2).publish(Bool(data=bool(m[3])))
        else:
            raise ValueError(kind)

    def close(self):
        rospy.signal_shutdown('done')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('t0', type=float)
    ap.add_argument('t1', type=float)
    ap.add_argument('out')
    ap.add_argument('--coop-node', required=True)
    ap.add_argument('--config-dir', default=DEFAULT_CONFIG)
    a = ap.parse_args()
    adapter = Ros1Adapter(a.config_dir, a.coop_node)
    try:
        res = replay_core.run(adapter, a.run, a.t0, a.t1, a.out)
    finally:
        adapter.close()
    res.update(ros='ros1', replace=True, run=os.path.basename(os.path.normpath(a.run)), t0=a.t0, t1=a.t1)
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res))


if __name__ == '__main__':
    main()
