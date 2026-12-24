#!/usr/bin/env python3
"""coop_node A/B replay, ROS 2 side: the three ROS 2 coop_nodes on a stored run's timeline (replay_core.py).

  drive_ros2.py <run dir> <t0> <t1> <out dir> [--replace] [--config-dir DIR]
--replace: the node's TEST ONLY test_replace_mate_map:=true, the team_known of the ROS 1 node of 6b88be5..388f144
(each message replaces the teammate's cells), for a line-for-line comparison with it; without it the node's only run
behaviour (the messages add up). Writes <out dir>/coop_cbba_<robot>.jsonl and summary.json.
The nodes run with their callback trace on (SKID_COOP_CALLBACK_TRACE=<out dir>/trace): a line per callback, written when
the callback has ended. The replay goes on only when the trace shows every published message (and the /clock time, and
the tick that time made due) as taken (class Taken); messages that were still out at an idle node are in summary.json
under "late".
"""
import argparse
import json
import os
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState
from std_msgs.msg import Bool, UInt8MultiArray
from geometry_msgs.msg import Transform

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_core  # noqa: E402
from coop_timeline import NS  # noqa: E402
from skid_coop import coop_logic as C  # noqa: E402  (coop_timeline put it on the path)

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'envs', 'common', 'ros1', 'skid_hardware',
                                              'config', 'coop'))


def stamp(t_ns):
    return Time(sec=int(t_ns // NS), nanosec=int(t_ns % NS))


def cloud(points, frame, t_ns):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp(t_ns)
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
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


class Taken(object):
    """What one coop_node has taken, read from its callback trace as the file grows."""

    def __init__(self, path):
        self.path, self.file, self.rest = path, None, ''
        self.count = {}        # topic -> callbacks ended
        self.clock = -1.0      # the last /clock time the node has
        self.tick_due = False  # that time (or one before it) made the tick due, and no tick has ended since

    def read(self):
        if self.file is None:
            if not os.path.exists(self.path):
                return
            self.file = open(self.path)
        lines = (self.rest + self.file.read()).split('\n')
        self.rest = lines.pop()  # a line still being written
        for line in lines:
            name, _, _, _, _, sim0, _, note = line.split(',', 7)
            if name == 'name':
                continue
            if name == 'clock':
                self.clock = float(sim0)
                if note.startswith('until_ns=') and int(note[9:]) <= 0:
                    self.tick_due = True
            elif name == 'tick':
                self.tick_due = False
            else:
                self.count[name] = self.count.get(name, 0) + 1


class Ros2Adapter(object):
    def __init__(self, config_dir, trace_dir):
        rclpy.init()
        os.makedirs(trace_dir, exist_ok=True)
        for r in replay_core.ROBOTS:  # an old trace would count as taken
            path = os.path.join(trace_dir, 'cb_trace_%s.csv' % r)
            if os.path.exists(path):
                os.remove(path)
        os.environ['SKID_COOP_CALLBACK_TRACE'] = trace_dir  # inherited by the nodes
        self.taken = {r: Taken(os.path.join(trace_dir, 'cb_trace_%s.csv' % r)) for r in replay_core.ROBOTS}
        self.sent = {}
        self.clock_s = -1.0
        self.node = rclpy.create_node('coop_replay_driver')
        self.config_dir = config_dir
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.pubs = {}
        self.link_in = []
        for r in replay_core.ROBOTS:
            for name in replay_core.LINK_NAMES:
                self.node.create_subscription(UInt8MultiArray, '/%s/skid/out/%s' % (r, name),
                                              lambda m, r=r, n=name: self.link_in.append((r, n, bytes(m.data))), 200)

    def pub(self, cls, topic, depth=200, latched=False):
        if topic not in self.pubs:
            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
            self.pubs[topic] = self.node.create_publisher(cls, topic, qos)
        return self.pubs[topic]

    def send(self, topic, msg):
        """Publish, and note that the node has to take it (a topic nobody subscribes in this configuration does not count)."""
        if self.pubs[topic].get_subscription_count() > 0:
            self.sent[topic] = self.sent.get(topic, 0) + 1
        self.pubs[topic].publish(msg)

    def pending(self):
        out = []
        for r, t in self.taken.items():
            t.read()
            if t.clock < self.clock_s - 1e-6:
                out.append('%s clock %.3f of %.3f' % (r, t.clock, self.clock_s))
            if t.tick_due:
                out.append('%s tick' % r)
        for topic, n in self.sent.items():
            have = self.taken[topic.split('/')[1]].count.get(topic, 0)
            if have < n:
                out.append('%s %d of %d' % (topic, have, n))
        return out

    def prepare(self, table):
        classes = {'cloud': PointCloud2, 'odom': Odometry, 'tf': TransformStamped, 'merge': CommergeMapMergeState, 'bool': Bool, 'bytes': UInt8MultiArray}
        for topic, kind, depth in table:
            # the Bools come from the rendezvous inlet, a latched (transient_local) publisher, and coop_node's
            # subscriptions of them are transient_local too (a volatile publisher would not connect)
            self.pub(classes[kind], topic, depth, latched=kind == 'bool')

    def matched(self, topic):
        return self.pubs[topic].get_subscription_count()

    def node_command(self, robot, params, log_dir):
        from ament_index_python.packages import get_package_prefix
        exe = os.path.join(get_package_prefix('skid_coop'), 'lib', 'skid_coop', 'coop_node')  # its own pid (idle check)
        argv = [exe, '--ros-args', '-r', '__ns:=/' + robot,
                '-p', 'use_sim_time:=true', '-p', 'config_dir:=' + self.config_dir, '-p', 'log_dir:=' + log_dir]
        for k, v in params.items():
            if isinstance(v, bool):
                v = 'true' if v else 'false'
            argv += ['-p', '%s:=%s' % (k, v)]
        return argv

    def set_clock(self, t_ns):
        self.clock_s = t_ns / float(NS)
        self.clock.publish(Clock(clock=stamp(t_ns)))

    def spin(self, seconds):
        rclpy.spin_once(self.node, timeout_sec=seconds)

    def take_link(self):
        out, self.link_in = self.link_in, []
        return out

    def give_link(self, dst, src, name, payload):
        self.send('/%s/skid/link/%s/%s' % (dst, src, name), UInt8MultiArray(data=list(payload)))

    def publish(self, m, t_ns):
        kind, r = m[0], m[1]
        p = '/%s/' % r
        if kind == 'known':
            self.send(p + 'gbplanner/coop/known', cloud(m[2], '%s/map' % r, t_ns))
        elif kind == 'team_known':
            self.send(p + 'gbplanner/coop/team_known', cloud(m[3], m[2], t_ns))
        elif kind == 'odom':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = m[2]
            o.pose.pose.orientation.w = 1.0
            self.send(p + 'gbplanner/odometry', o)
        elif kind == 'self':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.pose.pose.orientation.w = 1.0
            o.twist.twist.linear.x = float(m[2])
            self.send(p + 'gbplanner/coop/self', o)
        elif kind == 'mate_self':
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % m[2]
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = m[3]
            o.pose.pose.orientation.w = 1.0
            self.send(p + 'skid/link/%s/coop_self' % m[2], o)
        elif kind == 'mate':
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t_ns), m[2], m[3]
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(v) for v in m[4])
            o.pose.pose.orientation.w = 1.0
            o.twist.twist.linear.x = float(m[5])
            self.send(p + 'gbplanner/coop/mate', o)
        elif kind == 'mate_frame':
            o = TransformStamped()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t_ns), m[2], m[3]
            o.transform = transform_of(m[4])
            self.send(p + 'gbplanner/coop/mate_frame', o)
        elif kind == 'merge':
            o = CommergeMapMergeState()
            o.header.stamp, o.header.frame_id = stamp(t_ns), '%s/map' % r
            o.anchor_robot = r
            o.aligned_robots = list(m[2])
            o.local_map_frames = ['%s/map' % a for a in m[2]]
            o.transforms_common_from_local = [transform_of(T) for T in m[3]]
            o.accepted_alignment_count = int(m[4])
            self.send(p + 'skid/map_merge/state', o)
        elif kind == 'bool':
            self.send(p + m[2], Bool(data=bool(m[3])))
        else:
            raise ValueError(kind)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('t0', type=float)
    ap.add_argument('t1', type=float)
    ap.add_argument('out')
    ap.add_argument('--replace', action='store_true')
    ap.add_argument('--config-dir', default=DEFAULT_CONFIG)
    a = ap.parse_args()
    adapter = Ros2Adapter(a.config_dir, os.path.join(a.out, 'trace'))
    try:
        res = replay_core.run(adapter, a.run, a.t0, a.t1, a.out, {'test_replace_mate_map': True} if a.replace else {})
    finally:
        adapter.close()
    res.update(ros='ros2', replace=a.replace, run=os.path.basename(os.path.normpath(a.run)), t0=a.t0, t1=a.t1)
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res))


if __name__ == '__main__':
    main()
