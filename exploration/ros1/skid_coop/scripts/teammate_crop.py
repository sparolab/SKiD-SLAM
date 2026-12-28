#!/usr/bin/env python3
"""Teammate crop of the planner's map input (SKID_MASK_TEAMMATES=on; skid_coop.teammate_crop has the rule).

Params: ~robot, ~platform, ~mates (optional; a teammate on coop/mate is added with platform SKID_R<i>_PLATFORM), ~max_age_s (3.0), ~log_dir ('' none)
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
import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from skid_coop import teammate_crop as T


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Node:
    def __init__(self):
        ns = rospy.get_namespace().strip('/')
        self.robot = rospy.get_param('~robot', ns)
        self.platform = T.check_platform(rospy.get_param('~platform', 'scout'))
        mates = rospy.get_param('~mates', [])
        if isinstance(mates, str):
            mates = [m.strip() for m in mates.split(',') if m.strip()]
        plat = {m: T.platform_of(m, os.environ) for m in mates}
        # SKID_MASK_TEAMMATES_HEIGHT: the second instance, for CUTE's height map: the whole body, and the raw scan's stamp
        # may differ from the transform's (the height map itself uses the newest transform)
        self.tolerance = float(rospy.get_param('~transform_tolerance_s', 1e-3))
        self.crop = T.Crop(plat, float(rospy.get_param('~max_age_s', T.DEFAULT_MAX_AGE_S)), bool(rospy.get_param('~whole_body', False)))
        self.platforms = dict(plat)
        self.lock = threading.Lock()
        self.tf = deque(maxlen=200)       # (stamp, R, t)
        self.pending = deque(maxlen=20)   # clouds waiting for their transform
        self.own = None
        self.stats = dict(clouds=0, points=0, removed=0, unmatched=0, own_box=0, by_mate={}, with_mates=0)
        self.t_log = None
        log_dir = rospy.get_param('~log_dir', '')
        self.log = None
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self.log = open(os.path.join(log_dir, '%s_%s.jsonl' % (rospy.get_param('~log_name', 'teammate_crop'), self.robot)), 'a')
            self.write({'event': 'start', 'robot': self.robot, 'platform': self.platform, 'mates': plat,
                        'max_age_s': self.crop.max_age_s, 'margin_m': T.MARGIN_M,
                        'own_box': T.OWN_BOX.get(self.platform)})
        self.pub = rospy.Publisher('~cloud_out', PointCloud2, queue_size=4)
        rospy.Subscriber('~transform', TransformStamped, self.on_tf, queue_size=50)
        rospy.Subscriber('~cloud_in', PointCloud2, self.on_cloud, queue_size=4, buff_size=2 ** 24)
        rospy.Subscriber('gbplanner/coop/mate', Odometry, self.on_mate, queue_size=20)

    def platform_of(self, mate):
        if mate not in self.platforms:
            try:
                self.platforms[mate] = T.platform_of(mate, os.environ)
            except ValueError as error:   # a callback's exception would only be printed: end the node, visibly
                rospy.logfatal(str(error))
                rospy.signal_shutdown(str(error))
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
            self.crop.on_mate(mate, (p.x, p.y, p.z), msg.twist.twist.linear.x, msg.header.stamp.to_sec(),
                              platform=self.platform_of(mate))

    def on_tf(self, msg):
        tr, q = msg.transform.translation, msg.transform.rotation
        with self.lock:
            self.tf.append((msg.header.stamp.to_sec(), rot(q), np.array([tr.x, tr.y, tr.z])))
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
                s = msg.header.stamp.to_sec()
                match = min(self.tf, key=lambda x: abs(x[0] - s), default=None)
                if match is not None and abs(match[0] - s) >= self.tolerance:
                    match = None
                if match is None:
                    if self.tf and self.tf[-1][0] - s > 0.5 or rospy.get_time() - s > 0.5:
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
        raw = np.frombuffer(msg.data, np.uint8).reshape(n, msg.point_step)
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
        now = rospy.get_time()
        if self.t_log is None:
            self.t_log = now
        if now - self.t_log < 1.0:
            return
        self.t_log = now
        st = self.stats
        if st['clouds'] or st['unmatched']:
            self.write(dict({'event': 'crop', 'robot': self.robot, 'stamp_s': round(now, 2)}, **st))
        self.stats = dict(clouds=0, points=0, removed=0, unmatched=0, own_box=0, by_mate={}, with_mates=0)


if __name__ == '__main__':
    rospy.init_node('teammate_crop')
    Node()
    rospy.spin()
