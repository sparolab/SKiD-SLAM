#!/usr/bin/env python3
"""Map-input dump of one robot around its release (SKID_COOP_MAPDUMP=on, default off; diagnosis only).

What the planner's map (voxblox) of this robot is fed with, near the robot, for a window after the robot's release
from the rendezvous hold: its sensor_scan (sensor frame, points within ~radius_m of the sensor) with the
gbplanner/odometry pose received last, so that the occupied voxels in the robot's box can be rebuilt offline and
compared with the teammates' ground-truth positions.

Subscribes to the scan only inside the window (no cost before or after it).
  ~robot      robot name (namespace), e.g. robot2
  ~log_dir    output folder; the file is <log_dir>/map_dump_<robot>.bin
  ~window_s   window length after the release, simulated s (default 160)
  ~radius_m   crop radius around the sensor, m (default 5)
Release = the first falling edge of /<robot>/rf_arrival_hold (the arrival hold) or /<robot>/rssi_post_join_guidance
(ends at the whole-team release), skid_coop.release_trigger: a robot that joins without being held is released by
the whole team (0V4GS3 robot2 had no dump because only the hold was watched).

File: records, little endian: f64 stamp | 7 f64 odometry pose (x y z qx qy qz qw, <robot>/map) | u32 N | N x 3 f32
points (scan frame). Header line first: b'MDP1' then a u32 length and that many bytes of JSON (topic names, frames).
"""
import json
import threading
import os
import struct

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

from skid_coop.release_trigger import ReleaseTrigger


class MapDump(object):
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        self.log_dir = rospy.get_param('~log_dir', '')
        self.window = float(rospy.get_param('~window_s', 160.0))
        self.radius2 = float(rospy.get_param('~radius_m', 5.0)) ** 2
        r = '/' + self.robot + '/'
        self.scan_topic = r + 'sensor_scan'
        self.pose = None
        self.trigger = ReleaseTrigger()
        self.t_release = None
        self.sub_scan = None
        self.f = None
        self.records = 0
        self.lock = threading.Lock()
        rospy.Subscriber(r + 'gbplanner/odometry', Odometry, self.on_odom, queue_size=5)
        rospy.Subscriber(r + 'rf_arrival_hold', Bool, lambda m: self.on_signal('hold', m), queue_size=2)
        rospy.Subscriber(r + 'rssi_post_join_guidance', Bool, lambda m: self.on_signal('post_join_guidance', m),
                         queue_size=2)
        rospy.Timer(rospy.Duration(1.0), self.on_timer)
        rospy.loginfo('[map_dump] %s: waiting for the release (window %.0f s, radius %.1f m)', self.robot, self.window,
                      self.radius2 ** 0.5)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def on_signal(self, signal, m):
        now = rospy.Time.now().to_sec()
        if self.trigger.feed(signal, m.data, now):
            self.t_release = now
            path = os.path.join(self.log_dir, 'map_dump_%s.bin' % self.robot)
            self.f = open(path, 'wb')
            head = json.dumps({'robot': self.robot, 'scan_topic': self.scan_topic, 'release_s': self.t_release,
                               'release_cause': self.trigger.cause,
                               'window_s': self.window, 'pose_topic': 'gbplanner/odometry'}).encode()
            self.f.write(b'MDP1' + struct.pack('<I', len(head)) + head)
            self.sub_scan = rospy.Subscriber(self.scan_topic, PointCloud2, self.on_scan, queue_size=2,
                                             buff_size=2 ** 24)
            rospy.loginfo('[map_dump] %s released at %.1f s (%s): dumping to %s', self.robot, self.t_release,
                          self.trigger.cause, path)

    def on_scan(self, m):
        with self.lock:
            self._write(m)

    def _write(self, m):
        if self.f is None or self.pose is None:
            return
        off = {f.name: f.offset for f in m.fields}
        if not all(k in off for k in ('x', 'y', 'z')):
            return
        n = m.width * m.height
        a = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.stack([a[:, off[k]:off[k] + 4].copy().view('<f4')[:, 0] for k in ('x', 'y', 'z')], 1)
        xyz = xyz[np.isfinite(xyz).all(1)]
        xyz = xyz[(xyz ** 2).sum(1) <= self.radius2].astype('<f4')
        self.f.write(struct.pack('<d7dI', m.header.stamp.to_sec(), *self.pose, len(xyz)))
        self.f.write(xyz.tobytes())
        self.records += 1

    def on_timer(self, _):
        if self.t_release is not None and self.sub_scan is not None and \
                rospy.Time.now().to_sec() - self.t_release >= self.window:
            self.sub_scan.unregister()
            self.sub_scan = None
            with self.lock:
                self.f.close()
                self.f = None
            rospy.loginfo('[map_dump] %s: window over, %d scans written', self.robot, self.records)


if __name__ == '__main__':
    rospy.init_node('map_dump')
    MapDump()
    rospy.spin()
