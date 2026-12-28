#!/usr/bin/env python3
"""One robot's view of the cooperative stage (ROS 2 wrapper of skid_coop.coop_logic.CoopView).

rclpy twin of exploration/ros1/skid_coop/scripts/coop_view.py: the same parameters, topics, depths, logs
and files; the logic is coop_logic.py of exploration/common/skid_coop, installed from there. What differs is ROS
itself: latched topics are transient_local (depth 1), the 0.5 s tick is a timer on the node clock (use_sim_time),
and stamps are converted as rospy did (Time.from_sec / to_sec).

Params:  robot (default: the namespace), mates (string array or comma-separated), mode on|release (default on),
         period_s (mate_frame resend, default 2.0), log_dir (default '': no files),
         ask_missing (SKID_COOP_ASK_MISSING, default false): map and terrain announcements go out numbered, and what the
         link lost is asked for (skid_coop/coop_parts.py). Then, instead of coop_known on the link: skid/out/coop_parts,
         skid/out/coop_ask_to_<mate>, skid/out/coop_piece_to_<mate> and their skid/link/<mate>/... ; coop_node's terrain
         comes from coop/terrain_out (remapped in coop_node.launch.py) and goes to skid/link/<mate>/coop_terrain as before
In:   /<robot>/skid/map_merge/state           CommergeMapMergeState (anchor = robot, T(robot/map <- mate/map))
      /<robot>/gbplanner/coop/{known,self,status}   this robot's planner
      /<robot>/skid/link/<mate>/{coop_known,coop_self}   the teammates' announcements, as the relay delivers them
Out:  /<robot>/coop/joined                    Bool, latched
      /<robot>/skid/mates/<mate>/joined       Bool, latched
      /<robot>/gbplanner/coop/mate_frame      TransformStamped (header = mate's frame, T = mate's frame <- own)
      /<robot>/gbplanner/coop/team_known      PointCloud2 (a teammate's cells, in its frame)
      /<robot>/gbplanner/coop/mate            Odometry (teammate's pose in own frame, child = its frame,
                                              twist.linear.x = its speed)
      /<robot>/skid/out/{coop_known,coop_self}   this robot's announcements, for the relay
Log (log_dir): coop_view_<robot>.jsonl (events), coop_status_<robot>.jsonl, coop_known_<robot>.bin.
"""
import array
import json
import math
import os
import struct
import threading

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String, UInt8MultiArray

from skid_msgs.msg import CommergeMapMergeState
from skid_coop import coop_logic as C
from skid_coop import coop_parts as P

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_sec(stamp):
    """rospy Time.to_sec()."""
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


def from_sec(t):
    """rospy Time.from_sec(): whole seconds, then the rounded nanoseconds."""
    sec = int(math.floor(t))
    nsec = int(round((t - sec) * 1e9))
    if nsec >= 1000000000:
        sec, nsec = sec + 1, nsec - 1000000000
    return Time(sec=sec, nanosec=nsec)


def cloud_points(msg):
    """N x 4 float32 (x, y, z, intensity) of a PointCloud2 with these fields."""
    offsets = {f.name: f.offset for f in msg.fields}
    names = ['x', 'y', 'z', 'intensity']
    if any(n not in offsets for n in names) or msg.is_bigendian:
        return np.zeros((0, 4), np.float32)
    dtype = np.dtype({'names': names, 'formats': ['<f4'] * 4, 'offsets': [offsets[n] for n in names],
                      'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width * msg.height)
    return np.stack([a[n] for n in names], axis=1).astype(np.float32)


def cloud_of(points, frame, stamp):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
    msg.is_bigendian, msg.is_dense = False, True
    msg.point_step, msg.row_step = 16, 16 * len(points)
    msg.data = np.ascontiguousarray(points, dtype='<f4').tobytes()
    return msg


def bytes_msg(data):
    return UInt8MultiArray(data=array.array('B', bytes(data)))


def names_of(value):
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value if str(v)]
    return [v.strip() for v in str(value).split(',') if v.strip()]


class CoopViewNode(Node):
    def __init__(self):
        super().__init__('coop_view')
        dyn = ParameterDescriptor(dynamic_typing=True)
        self.robot = str(self.declare_parameter('robot', self.get_namespace().strip('/')).value)
        if not self.robot:
            raise ValueError('robot is not set and the node has no namespace')
        mates = self.declare_parameter('mates', '', dyn).value
        self.mates = [m for m in names_of(mates if mates is not None else '') if m != self.robot]
        self.log_dir = str(self.declare_parameter('log_dir', '').value)
        mode = str(self.declare_parameter('mode', 'on').value)
        period_s = float(self.declare_parameter('period_s', 2.0, dyn).value)
        self.view = C.CoopView(self.robot, self.mates, mode=mode, period_s=period_s)
        self.lock = threading.RLock()
        self.files = {}
        r = '/' + self.robot
        self.pub_joined = self.create_publisher(Bool, r + '/coop/joined', LATCHED)
        self.pub_mate_joined = {m: self.create_publisher(Bool, '%s/skid/mates/%s/joined' % (r, m), LATCHED)
                                for m in self.mates}
        self.pub_frame = self.create_publisher(TransformStamped, r + '/gbplanner/coop/mate_frame', 20)
        self.pub_known = self.create_publisher(PointCloud2, r + '/gbplanner/coop/team_known', 200)
        self.pub_mate = self.create_publisher(Odometry, r + '/gbplanner/coop/mate', 20)
        self.parts = None
        if bool(self.declare_parameter('ask_missing', False).value):
            self.parts = P.Parts(self.robot, self.mates, struct.unpack('<I', os.urandom(4))[0])
            self.out_parts = self.create_publisher(UInt8MultiArray, r + '/skid/out/coop_parts', 200)
            self.out_to = {}
            for m in self.mates:
                ask = self.create_publisher(UInt8MultiArray, '%s/skid/out/coop_ask_to_%s' % (r, m), 50)
                self.out_to[m, P.REQUEST] = self.out_to[m, P.ACK] = ask  # one publisher for both, as in ROS 1
                self.out_to[m, P.PIECE] = self.create_publisher(UInt8MultiArray,
                                                                '%s/skid/out/coop_piece_to_%s' % (r, m), 50)
            self.pub_terrain = {m: self.create_publisher(UInt8MultiArray, '%s/skid/link/%s/coop_terrain' % (r, m), 200)
                                for m in self.mates}
        else:
            self.out_known = self.create_publisher(PointCloud2, r + '/skid/out/coop_known', 200)
        self.out_self = self.create_publisher(Odometry, r + '/skid/out/coop_self', 20)
        self.emit(self.view.initial())
        self.log({'event': 'config', 'robot': self.robot, 'mates': self.mates, 'mode': self.view.mode})
        self.create_subscription(CommergeMapMergeState, r + '/skid/map_merge/state', self.on_merge, 2)
        self.create_subscription(PointCloud2, r + '/gbplanner/coop/known', self.on_own_known, 200)
        self.create_subscription(Odometry, r + '/gbplanner/coop/self', self.on_own_self, 20)
        self.create_subscription(String, r + '/gbplanner/coop/status', self.on_own_status, 100)
        for m in self.mates:
            if self.parts is None:
                self.create_subscription(PointCloud2, '%s/skid/link/%s/coop_known' % (r, m),
                                         lambda msg, m=m: self.on_mate_known(msg, m), 200)
            else:
                for name in ('coop_parts', 'coop_ask_to_' + self.robot, 'coop_piece_to_' + self.robot):
                    self.create_subscription(UInt8MultiArray, '%s/skid/link/%s/%s' % (r, m, name),
                                             lambda msg, m=m: self.on_parts(msg, m), 200)
            self.create_subscription(Odometry, '%s/skid/link/%s/coop_self' % (r, m),
                                     lambda msg, m=m: self.on_mate_self(msg, m), 20)
        if self.parts is not None:
            self.parts_logged = 0.0
            self.create_subscription(UInt8MultiArray, r + '/coop/terrain_out', self.on_own_terrain, 200)
            self.parts_timer = self.create_timer(0.5 * P.PIECE_PAUSE_S, self.parts_tick)
        self.timer = self.create_timer(0.5, self.tick)

    def get_time(self):
        """rospy.get_time(): the node clock (simulated with use_sim_time) in seconds."""
        sec, nsec = self.get_clock().now().seconds_nanoseconds()
        return float(sec) + 1e-9 * float(nsec)

    # ---- log ----
    def out(self, name, mode):
        if not self.log_dir:
            return None
        if name not in self.files:
            self.files[name] = open(os.path.join(self.log_dir, name), mode)
        return self.files[name]

    def log(self, event):
        event.setdefault('stamp_s', round(self.get_time(), 3))
        f = self.out('coop_view_%s.jsonl' % self.robot, 'a')
        if f:
            f.write(json.dumps(event) + '\n')
            f.flush()

    def close(self):
        with self.lock:
            if self.parts is not None:
                self.log({'event': 'parts', 'own': [len(self.parts.own.store[s]) for s in P.STREAMS],
                          'mates': self.parts.state()})
            for f in self.files.values():
                f.close()
            self.files = {}
            self.log_dir = ''

    # ---- outputs ----
    def emit(self, outputs):
        for o in outputs:
            if isinstance(o, C.Joined):
                self.pub_joined.publish(Bool(data=bool(o.value)))
                if o.value:
                    self.get_logger().warning('%s joined (own merge)' % self.robot)
            elif isinstance(o, C.MateJoined):
                self.pub_mate_joined[o.mate].publish(Bool(data=bool(o.value)))
            elif isinstance(o, C.MateFrame):
                msg = TransformStamped()
                msg.header.stamp = from_sec(o.stamp)
                msg.header.frame_id = o.mate_frame
                msg.child_frame_id = o.own_frame
                q = C.quaternion_of(o.T[:3, :3])
                msg.transform.rotation.x, msg.transform.rotation.y = float(q[0]), float(q[1])
                msg.transform.rotation.z, msg.transform.rotation.w = float(q[2]), float(q[3])
                msg.transform.translation.x, msg.transform.translation.y = float(o.T[0, 3]), float(o.T[1, 3])
                msg.transform.translation.z = float(o.T[2, 3])
                self.pub_frame.publish(msg)
            elif isinstance(o, C.TeamKnown):
                self.pub_known.publish(cloud_of(o.points, o.frame, from_sec(o.stamp)))
            elif isinstance(o, C.MatePose):
                msg = Odometry()
                msg.header.stamp = from_sec(o.stamp)
                msg.header.frame_id = o.own_frame
                msg.child_frame_id = o.mate_frame
                p = msg.pose.pose.position
                p.x, p.y, p.z = (float(v) for v in o.position)
                msg.pose.pose.orientation.w = 1.0
                msg.twist.twist.linear.x = float(o.speed)
                self.pub_mate.publish(msg)
        for event in self.view.events:
            self.log(event)
        del self.view.events[:]

    # ---- inputs ----
    def on_merge(self, msg):
        transforms = [C.matrix_of(T.rotation, T.translation) for T in msg.transforms_common_from_local]
        with self.lock:
            self.emit(self.view.on_merge(list(msg.aligned_robots), transforms, list(msg.local_map_frames)))

    def on_own_known(self, msg):
        if self.parts is None:
            self.out_known.publish(msg)
        points = cloud_points(msg)
        with self.lock:
            if self.parts is not None:
                self.send(self.parts.announce(P.MAP, to_sec(msg.header.stamp), msg.header.frame_id, points,
                                              self.get_time()))
            self.emit(self.view.on_own_known(msg.header.frame_id))
            f = self.out('coop_known_%s.bin' % self.robot, 'ab')
            if f and len(points):
                f.write(struct.pack('<dI', to_sec(msg.header.stamp), len(points)))
                f.write(points.tobytes())
                f.flush()

    def on_own_self(self, msg):
        self.out_self.publish(msg)
        with self.lock:
            self.emit(self.view.on_own_self(msg.header.frame_id))

    def on_own_status(self, msg):
        with self.lock:
            f = self.out('coop_status_%s.jsonl' % self.robot, 'a')
            if f:
                f.write(msg.data + '\n')
                f.flush()

    def on_mate_known(self, msg, mate):
        points = cloud_points(msg)
        with self.lock:
            self.emit(self.view.on_mate_known(mate, points, msg.header.frame_id, to_sec(msg.header.stamp)))

    # ---- numbered announcements (ask_missing) ----
    def send(self, messages):
        for to, kind, data in messages:
            (self.out_parts if to is None else self.out_to[to, kind]).publish(bytes_msg(data))

    def on_own_terrain(self, msg):
        with self.lock:
            self.send(self.parts.announce(P.TERRAIN, 0.0, '', bytes(msg.data), self.get_time()))

    def on_parts(self, msg, mate):
        with self.lock:
            try:
                messages, handed_on = self.parts.receive(mate, bytes(msg.data), self.get_time())
            except (ValueError, struct.error) as error:
                self.get_logger().warning('%s: message of %s not read: %s' % (self.robot, mate, error),
                                          throttle_duration_sec=5.0)
                return
            self.send(messages)
            for m, a in handed_on:
                if a.stream == P.MAP:
                    self.emit(self.view.on_mate_known(m, a.data, a.frame, a.stamp))
                else:
                    self.pub_terrain[m].publish(bytes_msg(a.data))

    def parts_tick(self):
        now = self.get_time()
        if now <= 0:
            return
        with self.lock:
            self.send(self.parts.tick(now))
            events, self.parts.events = self.parts.events, []
            for event in events:
                self.log(event)
                if event['event'] == 'no_parts_from':
                    self.get_logger().warning(
                        '%s hears %s but gets no numbered map parts from it: is SKID_COOP_ASK_MISSING the same for all '
                        'robots and the link relay?' % (self.robot, event['mate']))
            if now - self.parts_logged >= 60.0:     # what is known to be missing, once a minute
                self.parts_logged = now
                self.log({'event': 'parts', 'own': [len(self.parts.own.store[s]) for s in P.STREAMS],
                          'mates': self.parts.state()})

    def on_mate_self(self, msg, mate):
        p = msg.pose.pose.position
        with self.lock:
            if self.parts is not None:
                self.parts.hear(mate, self.get_time())
            self.emit(self.view.on_mate_self(mate, msg.header.frame_id, (p.x, p.y, p.z), msg.twist.twist.linear.x,
                                             to_sec(msg.header.stamp)))

    def tick(self):
        now = self.get_time()
        if now <= 0:
            return
        with self.lock:
            self.emit(self.view.tick(now))


def main():
    rclpy.init()
    node = None
    try:
        node = CoopViewNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
