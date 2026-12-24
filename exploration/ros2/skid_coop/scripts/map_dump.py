#!/usr/bin/env python3
"""Map-input dump of one robot around its release (SKID_COOP_MAPDUMP=on, default off; diagnosis only).

rclpy twin of exploration/envs/common/ros1/skid_coop/scripts/map_dump.py: the same parameters, topics, depths,
release rule (the ROS 1 package's skid_coop.release_trigger) and file format. The 1 s timer runs on the node clock
(use_sim_time); the scan subscription is destroyed at the end of the window as ROS 1 unregistered it.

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
import os
import struct
import threading

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

from skid_coop.release_trigger import ReleaseTrigger

# the inlet's rf_arrival_hold and rssi_post_join_guidance are latched (transient_local): so are these subscriptions,
# so that a map_dump started after the last change still gets it, as in ROS 1 (exploration/ros2/QOS.md)
LATCHED_IN = QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_sec(stamp):
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


class MapDump(Node):
    def __init__(self):
        super().__init__('map_dump')
        self.robot = str(self.declare_parameter('robot', '').value)
        if not self.robot:
            raise ValueError('~robot is required')
        self.log_dir = str(self.declare_parameter('log_dir', '').value)
        self.window = float(self.declare_parameter('window_s', 160.0).value)
        self.radius2 = float(self.declare_parameter('radius_m', 5.0).value) ** 2
        r = '/' + self.robot + '/'
        self.scan_topic = r + 'sensor_scan'
        self.pose = None
        self.trigger = ReleaseTrigger()
        self.t_release = None
        self.sub_scan = None
        self.f = None
        self.records = 0
        self.lock = threading.Lock()
        self.create_subscription(Odometry, r + 'gbplanner/odometry', self.on_odom, 5)
        self.create_subscription(Bool, r + 'rf_arrival_hold', lambda m: self.on_signal('hold', m), LATCHED_IN)
        self.create_subscription(Bool, r + 'rssi_post_join_guidance',
                                 lambda m: self.on_signal('post_join_guidance', m), LATCHED_IN)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info('[map_dump] %s: waiting for the release (window %.0f s, radius %.1f m)'
                               % (self.robot, self.window, self.radius2 ** 0.5))

    def now_s(self):
        sec, nsec = self.get_clock().now().seconds_nanoseconds()
        return float(sec) + 1e-9 * float(nsec)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    def on_signal(self, signal, m):
        now = self.now_s()
        if self.trigger.feed(signal, m.data, now):
            self.t_release = now
            path = os.path.join(self.log_dir, 'map_dump_%s.bin' % self.robot)
            self.f = open(path, 'wb')
            head = json.dumps({'robot': self.robot, 'scan_topic': self.scan_topic, 'release_s': self.t_release,
                               'release_cause': self.trigger.cause,
                               'window_s': self.window, 'pose_topic': 'gbplanner/odometry'}).encode()
            self.f.write(b'MDP1' + struct.pack('<I', len(head)) + head)
            self.sub_scan = self.create_subscription(PointCloud2, self.scan_topic, self.on_scan, 2)
            self.get_logger().info('[map_dump] %s released at %.1f s (%s): dumping to %s'
                                   % (self.robot, self.t_release, self.trigger.cause, path))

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
        a = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(n, m.point_step)
        xyz = np.stack([a[:, off[k]:off[k] + 4].copy().view('<f4')[:, 0] for k in ('x', 'y', 'z')], 1)
        xyz = xyz[np.isfinite(xyz).all(1)]
        xyz = xyz[(xyz ** 2).sum(1) <= self.radius2].astype('<f4')
        self.f.write(struct.pack('<d7dI', to_sec(m.header.stamp), *self.pose, len(xyz)))
        self.f.write(xyz.tobytes())
        self.records += 1

    def on_timer(self):
        if self.t_release is not None and self.sub_scan is not None and \
                self.now_s() - self.t_release >= self.window:
            self.destroy_subscription(self.sub_scan)
            self.sub_scan = None
            with self.lock:
                self.f.close()
                self.f = None
            self.get_logger().info('[map_dump] %s: window over, %d scans written' % (self.robot, self.records))


def main():
    rclpy.init()
    node = MapDump()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
