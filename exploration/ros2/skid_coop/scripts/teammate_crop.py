#!/usr/bin/env python3
"""Teammate crop of the planner's map input (SKID_MASK_TEAMMATES=on; skid_coop.teammate_crop has the rule).

rclpy twin of exploration/ros1/skid_coop/scripts/teammate_crop.py: the same parameters, topics (~ is
this node's private namespace, as in ROS 1), depths, rule (the ROS 1 package's skid_coop.teammate_crop) and log.
ROS 1's buff_size has no ROS 2 counterpart; a platform error in a callback ends the node (rclpy re-raises it), as
the ROS 1 node did with signal_shutdown.

Params: ~robot, ~platform, ~mates (optional; a teammate on coop/mate is added with platform SKID_R<i>_PLATFORM), ~max_age_s (3.0), ~log_dir ('' none),
        ~whole_body (false), ~transform_tolerance_s (0.001), ~log_name ('teammate_crop'): the second instance of
        SKID_MASK_TEAMMATES_HEIGHT, for CUTE's height map, cuts the whole body, takes the nearest transform within the
        tolerance (the raw scan's stamp may differ from the transform's) and writes its own log
In:   ~cloud_in (PointCloud2, any frame), ~transform (TransformStamped own map <- cloud frame, same stamp: the
      gbplanner/sensor_transform voxblox uses), /<robot>/gbplanner/coop/mate (Odometry, teammate in own frame;
      child_frame_id <mate>/map, twist.linear.x its speed)
Out:  ~cloud_out (the cloud without the teammates' points, same frame, fields and stamp)
A cloud without its transform within 0.5 s is passed on whole (counted as unmatched).
Log (log_dir): teammate_crop_<robot>.jsonl, one line per second with points removed (per mate), clouds, and points
removed inside the own planner box (OWN_BOX).
"""
import json
import os
import threading
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node as RosNode
from sensor_msgs.msg import PointCloud2

from skid_coop import teammate_crop as T


def to_sec(stamp):
    return float(stamp.sec) + 1e-9 * float(stamp.nanosec)


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Node(RosNode):
    def __init__(self):
        super().__init__('teammate_crop')
        dyn = ParameterDescriptor(dynamic_typing=True)
        ns = self.get_namespace().strip('/')
        self.robot = str(self.declare_parameter('robot', ns).value)
        self.platform = T.check_platform(str(self.declare_parameter('platform', 'scout').value))
        mates = self.declare_parameter('mates', '', dyn).value or []
        if isinstance(mates, str):
            mates = [m.strip() for m in mates.split(',') if m.strip()]
        mates = [str(m) for m in mates]
        plat = {m: T.platform_of(m, os.environ) for m in mates}
        max_age_s = float(self.declare_parameter('max_age_s', float(T.DEFAULT_MAX_AGE_S), dyn).value)
        # SKID_MASK_TEAMMATES_HEIGHT: the second instance, for CUTE's height map: the whole body, and the raw scan's stamp
        # may differ from the transform's (the height map itself uses the newest transform)
        self.tolerance = float(self.declare_parameter('transform_tolerance_s', 1e-3, dyn).value)
        self.crop = T.Crop(plat, max_age_s, bool(self.declare_parameter('whole_body', False).value))
        self.platforms = dict(plat)
        self.lock = threading.Lock()
        self.tf = deque(maxlen=200)       # (stamp, R, t)
        self.pending = deque(maxlen=20)   # clouds waiting for their transform
        self.own = None
        self.stats = dict(clouds=0, points=0, removed=0, unmatched=0, own_box=0, by_mate={}, with_mates=0)
        self.t_log = None
        log_dir = str(self.declare_parameter('log_dir', '').value)
        self.log = None
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            log_name = str(self.declare_parameter('log_name', 'teammate_crop').value)
            self.log = open(os.path.join(log_dir, '%s_%s.jsonl' % (log_name, self.robot)), 'a')
            self.write({'event': 'start', 'robot': self.robot, 'platform': self.platform, 'mates': plat,
                        'max_age_s': self.crop.max_age_s, 'margin_m': T.MARGIN_M,
                        'own_box': T.OWN_BOX.get(self.platform)})
        self.pub = self.create_publisher(PointCloud2, '~/cloud_out', 4)
        self.create_subscription(TransformStamped, '~/transform', self.on_tf, 50)
        self.create_subscription(PointCloud2, '~/cloud_in', self.on_cloud, 4)
        self.create_subscription(Odometry, 'gbplanner/coop/mate', self.on_mate, 20)

    def get_time(self):
        sec, nsec = self.get_clock().now().seconds_nanoseconds()
        return float(sec) + 1e-9 * float(nsec)

    def platform_of(self, mate):
        if mate not in self.platforms:
            try:
                self.platforms[mate] = T.platform_of(mate, os.environ)
            except ValueError as error:   # ends the node, visibly (rclpy re-raises a callback's exception)
                self.get_logger().fatal(str(error))
                raise
        return self.platforms[mate]

    def write(self, d):
        if self.log:
            self.log.write(json.dumps(d) + '\n')
            self.log.flush()

    def on_mate(self, msg):
        mate = msg.child_frame_id.split('/')[0]
        p = msg.pose.pose.position
        with self.lock:
            self.crop.on_mate(mate, (p.x, p.y, p.z), msg.twist.twist.linear.x, to_sec(msg.header.stamp),
                              platform=self.platform_of(mate))

    def on_tf(self, msg):
        tr, q = msg.transform.translation, msg.transform.rotation
        with self.lock:
            self.tf.append((to_sec(msg.header.stamp), rot(q), np.array([tr.x, tr.y, tr.z])))
        self.flush()

    def on_cloud(self, msg):
        with self.lock:
            self.pending.append(msg)
        self.flush()

    def flush(self):
        out = []
        with self.lock:
            while self.pending:
                msg = self.pending[0]
                s = to_sec(msg.header.stamp)
                match = min(self.tf, key=lambda x: abs(x[0] - s), default=None)
                if match is not None and abs(match[0] - s) >= self.tolerance:
                    match = None
                if match is None:
                    if self.tf and self.tf[-1][0] - s > 0.5 or self.get_time() - s > 0.5:
                        self.pending.popleft()
                        self.stats['unmatched'] += 1
                        out.append(msg)
                        continue
                    break
                self.pending.popleft()
                out.append(self.cropped(msg, match))
        for m in out:
            self.pub.publish(m)
        self.tick()

    def cropped(self, msg, tf):
        s, R, t = tf
        n = msg.width * msg.height
        self.stats['clouds'] += 1
        self.stats['points'] += n
        if n == 0 or not self.crop.volumes(s):
            return msg
        self.stats['with_mates'] += 1
        off = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(n, msg.point_step)
        xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view('<f4')[:, 0] for k in 'xyz'], axis=1).astype(float)
        world = xyz @ R.T + t
        keep, removed = self.crop.keep(world, s)
        if not removed:
            return msg
        own = int(T.in_own_box(world[~keep], self.platform, t).sum())
        self.stats['removed'] += int((~keep).sum())
        self.stats['own_box'] += own
        for k, v in removed.items():
            self.stats['by_mate'][k] = self.stats['by_mate'].get(k, 0) + v
        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, int(keep.sum())
        out.fields, out.is_bigendian, out.point_step = msg.fields, msg.is_bigendian, msg.point_step
        out.row_step = out.point_step * out.width
        out.is_dense = msg.is_dense
        out.data = raw[keep].tobytes()
        return out

    def tick(self):
        now = self.get_time()
        if self.t_log is None:
            self.t_log = now
        if now - self.t_log < 1.0:
            return
        self.t_log = now
        st = self.stats
        if st['clouds'] or st['unmatched']:
            self.write(dict({'event': 'crop', 'robot': self.robot, 'stamp_s': round(now, 2)}, **st))
        self.stats = dict(clouds=0, points=0, removed=0, unmatched=0, own_box=0, by_mate={}, with_mates=0)


def main():
    rclpy.init()
    node = Node()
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
