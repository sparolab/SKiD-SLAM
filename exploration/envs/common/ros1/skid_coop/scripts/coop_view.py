#!/usr/bin/env python3
"""One robot's view of the cooperative stage (ROS 1 wrapper of skid_coop.coop_logic.CoopView).

Replaces, per robot, the source stack's central gbplanner_coop_team.py (merge mode): the team is what this robot's own
merge holds, the transforms are its own, and the teammates' announcements come over the link.

Params:  ~robot (default: the namespace), ~mates (list or comma-separated), ~mode on|release (default on),
         ~period_s (mate_frame resend, default 2.0), ~log_dir (default '': no files),
         ~ask_missing (SKID_COOP_ASK_MISSING, default false): map and terrain announcements go out numbered, and what the
         link lost is asked for (skid_coop/coop_parts.py). Then, instead of coop_known on the link: skid/out/coop_parts,
         skid/out/coop_ask_to_<mate>, skid/out/coop_piece_to_<mate> and their skid/link/<mate>/... ; coop_node's terrain
         comes from coop/terrain_out (remapped in skid_robot.launch) and goes to skid/link/<mate>/coop_terrain as before
In:   /<robot>/skid/map_merge/state           CommergeMapMergeState (anchor = robot, T(robot/map <- mate/map))
      /<robot>/gbplanner/coop/{known,self,status}   this robot's planner
      /<robot>/skid/link/<mate>/{coop_known,coop_self}   the teammates' announcements, as the relay delivers them
Out:  /<robot>/coop/joined                    Bool, latched
      /<robot>/skid/mates/<mate>/joined       Bool, latched (the inlet's team_joined_ is remapped here)
      /<robot>/gbplanner/coop/mate_frame      TransformStamped (header = mate's frame, T = mate's frame <- own)
      /<robot>/gbplanner/coop/team_known      PointCloud2 (a teammate's cells, in its frame)
      /<robot>/gbplanner/coop/mate            Odometry (teammate's pose in own frame, child = its frame,
                                              twist.linear.x = its speed)
      /<robot>/skid/out/{coop_known,coop_self}   this robot's announcements, for the relay (the planner status is
                                              only logged here, coop_status_<robot>.jsonl: no teammate reads it)
Log (log_dir): coop_view_<robot>.jsonl (events), coop_status_<robot>.jsonl, coop_known_<robot>.bin (as the central
      node wrote them, for tools/scene_runs/coop_report.py).
"""
import json
import os
import struct
import threading

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String, UInt8MultiArray

from skid_msgs.msg import CommergeMapMergeState
from skid_coop import coop_logic as C
from skid_coop import coop_parts as P


def cloud_points(msg):
    """N x 4 float32 (x, y, z, intensity) of a PointCloud2 with these fields."""
    offsets = {f.name: f.offset for f in msg.fields}
    names = ['x', 'y', 'z', 'intensity']
    if any(n not in offsets for n in names) or msg.is_bigendian:
        return np.zeros((0, 4), np.float32)
    dtype = np.dtype({'names': names, 'formats': ['<f4'] * 4, 'offsets': [offsets[n] for n in names],
                      'itemsize': msg.point_step})
    a = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
    return np.stack([a[n] for n in names], axis=1).astype(np.float32)


def cloud_of(points, frame, stamp):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
    msg.is_bigendian, msg.is_dense = False, True
    msg.point_step, msg.row_step = 16, 16 * len(points)
    msg.data = np.ascontiguousarray(points, dtype='<f4').tobytes()
    return msg


def names_of(value):
    if isinstance(value, (list, tuple)):
        return [str(v) for v in value if str(v)]
    return [v.strip() for v in str(value).split(',') if v.strip()]


class CoopViewNode(object):
    def __init__(self):
        self.robot = str(rospy.get_param('~robot', rospy.get_namespace().strip('/')))
        if not self.robot:
            raise ValueError('~robot is not set and the node has no namespace')
        self.mates = [m for m in names_of(rospy.get_param('~mates', '')) if m != self.robot]
        self.log_dir = rospy.get_param('~log_dir', '')
        self.view = C.CoopView(self.robot, self.mates, mode=str(rospy.get_param('~mode', 'on')),
                               period_s=float(rospy.get_param('~period_s', 2.0)))
        self.lock = threading.RLock()
        self.files = {}
        r = '/' + self.robot
        self.pub_joined = rospy.Publisher(r + '/coop/joined', Bool, queue_size=1, latch=True)
        self.pub_mate_joined = {m: rospy.Publisher('%s/skid/mates/%s/joined' % (r, m), Bool, queue_size=1, latch=True)
                                for m in self.mates}
        self.pub_frame = rospy.Publisher(r + '/gbplanner/coop/mate_frame', TransformStamped, queue_size=20)
        self.pub_known = rospy.Publisher(r + '/gbplanner/coop/team_known', PointCloud2, queue_size=200)
        self.pub_mate = rospy.Publisher(r + '/gbplanner/coop/mate', Odometry, queue_size=20)
        self.parts = None
        if rospy.get_param('~ask_missing', False):
            self.parts = P.Parts(self.robot, self.mates, struct.unpack('<I', os.urandom(4))[0])
            self.out_parts = rospy.Publisher(r + '/skid/out/coop_parts', UInt8MultiArray, queue_size=200)
            self.out_to = {(m, kind): rospy.Publisher('%s/skid/out/%s_to_%s' % (r, name, m), UInt8MultiArray, queue_size=50)
                           for m in self.mates for kind, name in ((P.REQUEST, 'coop_ask'), (P.ACK, 'coop_ask'),
                                                                  (P.PIECE, 'coop_piece'))}
            self.pub_terrain = {m: rospy.Publisher('%s/skid/link/%s/coop_terrain' % (r, m), UInt8MultiArray, queue_size=200)
                                for m in self.mates}
        else:
            self.out_known = rospy.Publisher(r + '/skid/out/coop_known', PointCloud2, queue_size=200)
        self.out_self = rospy.Publisher(r + '/skid/out/coop_self', Odometry, queue_size=20)
        self.emit(self.view.initial())
        self.log({'event': 'config', 'robot': self.robot, 'mates': self.mates, 'mode': self.view.mode})
        rospy.Subscriber(r + '/skid/map_merge/state', CommergeMapMergeState, self.on_merge, queue_size=2)
        rospy.Subscriber(r + '/gbplanner/coop/known', PointCloud2, self.on_own_known, queue_size=200)
        rospy.Subscriber(r + '/gbplanner/coop/self', Odometry, self.on_own_self, queue_size=20)
        rospy.Subscriber(r + '/gbplanner/coop/status', String, self.on_own_status, queue_size=100)
        for m in self.mates:
            if self.parts is None:
                rospy.Subscriber('%s/skid/link/%s/coop_known' % (r, m), PointCloud2, self.on_mate_known, m, queue_size=200)
            else:
                for name in ('coop_parts', 'coop_ask_to_' + self.robot, 'coop_piece_to_' + self.robot):
                    rospy.Subscriber('%s/skid/link/%s/%s' % (r, m, name), UInt8MultiArray, self.on_parts, m, queue_size=200)
            rospy.Subscriber('%s/skid/link/%s/coop_self' % (r, m), Odometry, self.on_mate_self, m, queue_size=20)
        if self.parts is not None:
            self.parts_logged = 0.0
            rospy.Subscriber(r + '/coop/terrain_out', UInt8MultiArray, self.on_own_terrain, queue_size=200)
            self.parts_timer = rospy.Timer(rospy.Duration(0.5 * P.PIECE_PAUSE_S), self.parts_tick)
        self.timer = rospy.Timer(rospy.Duration(0.5), self.tick)
        rospy.on_shutdown(self.close)

    # ---- log ----
    def out(self, name, mode):
        if not self.log_dir:
            return None
        if name not in self.files:
            self.files[name] = open(os.path.join(self.log_dir, name), mode)
        return self.files[name]

    def log(self, event):
        event.setdefault('stamp_s', round(rospy.get_time(), 3))
        f = self.out('coop_view_%s.jsonl' % self.robot, 'a')
        if f:
            f.write(json.dumps(event) + '\n')
            f.flush()

    def close(self):
        with self.lock:
            if self.parts is not None:
                self.log({'event': 'parts', 'own': [len(self.parts.own.store[s]) for s in P.STREAMS], 'mates': self.parts.state()})
            for f in self.files.values():
                f.close()
            self.files = {}
            self.log_dir = ''

    # ---- outputs ----
    def emit(self, outputs):
        for o in outputs:
            if isinstance(o, C.Joined):
                self.pub_joined.publish(Bool(o.value))
                if o.value:
                    rospy.logwarn('%s joined (own merge)', self.robot)
            elif isinstance(o, C.MateJoined):
                self.pub_mate_joined[o.mate].publish(Bool(o.value))
            elif isinstance(o, C.MateFrame):
                msg = TransformStamped()
                msg.header.stamp = rospy.Time.from_sec(o.stamp)
                msg.header.frame_id = o.mate_frame
                msg.child_frame_id = o.own_frame
                q = C.quaternion_of(o.T[:3, :3])
                msg.transform.rotation.x, msg.transform.rotation.y = q[0], q[1]
                msg.transform.rotation.z, msg.transform.rotation.w = q[2], q[3]
                msg.transform.translation.x, msg.transform.translation.y = o.T[0, 3], o.T[1, 3]
                msg.transform.translation.z = o.T[2, 3]
                self.pub_frame.publish(msg)
            elif isinstance(o, C.TeamKnown):
                self.pub_known.publish(cloud_of(o.points, o.frame, rospy.Time.from_sec(o.stamp)))
            elif isinstance(o, C.MatePose):
                msg = Odometry()
                msg.header.stamp = rospy.Time.from_sec(o.stamp)
                msg.header.frame_id = o.own_frame
                msg.child_frame_id = o.mate_frame
                p = msg.pose.pose.position
                p.x, p.y, p.z = o.position
                msg.pose.pose.orientation.w = 1.0
                msg.twist.twist.linear.x = o.speed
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
                self.send(self.parts.announce(P.MAP, msg.header.stamp.to_sec(), msg.header.frame_id, points,
                                              rospy.get_time()))
            self.emit(self.view.on_own_known(msg.header.frame_id))
            f = self.out('coop_known_%s.bin' % self.robot, 'ab')
            if f and len(points):
                f.write(struct.pack('<dI', msg.header.stamp.to_sec(), len(points)))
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
            self.emit(self.view.on_mate_known(mate, points, msg.header.frame_id, msg.header.stamp.to_sec()))

    # ---- numbered announcements (~ask_missing) ----
    def send(self, messages):
        for to, kind, data in messages:
            (self.out_parts if to is None else self.out_to[to, kind]).publish(UInt8MultiArray(data=data))

    def on_own_terrain(self, msg):
        with self.lock:
            self.send(self.parts.announce(P.TERRAIN, 0.0, '', msg.data, rospy.get_time()))

    def on_parts(self, msg, mate):
        with self.lock:
            try:
                messages, handed_on = self.parts.receive(mate, msg.data, rospy.get_time())
            except (ValueError, struct.error) as error:
                rospy.logwarn_throttle(5, '%s: message of %s not read: %s' % (self.robot, mate, error))
                return
            self.send(messages)
            for m, a in handed_on:
                if a.stream == P.MAP:
                    self.emit(self.view.on_mate_known(m, a.data, a.frame, a.stamp))
                else:
                    self.pub_terrain[m].publish(UInt8MultiArray(data=a.data))

    def parts_tick(self, _event):
        now = rospy.get_time()
        if now <= 0:
            return
        with self.lock:
            self.send(self.parts.tick(now))
            events, self.parts.events = self.parts.events, []
            for event in events:
                self.log(event)
                if event['event'] == 'no_parts_from':
                    rospy.logwarn('%s hears %s but gets no numbered map parts from it: is SKID_COOP_ASK_MISSING the same for all '
                                  'robots and the link relay?', self.robot, event['mate'])
            if now - self.parts_logged >= 60.0:     # what is known to be missing, once a minute
                self.parts_logged = now
                self.log({'event': 'parts', 'own': [len(self.parts.own.store[s]) for s in P.STREAMS], 'mates': self.parts.state()})

    def on_mate_self(self, msg, mate):
        p = msg.pose.pose.position
        with self.lock:
            if self.parts is not None:
                self.parts.hear(mate, rospy.get_time())
            self.emit(self.view.on_mate_self(mate, msg.header.frame_id, (p.x, p.y, p.z), msg.twist.twist.linear.x,
                                             msg.header.stamp.to_sec()))

    def tick(self, _event):
        now = rospy.get_time()
        if now <= 0:
            return
        with self.lock:
            self.emit(self.view.tick(now))


if __name__ == '__main__':
    rospy.init_node('coop_view')
    CoopViewNode()
    rospy.spin()
