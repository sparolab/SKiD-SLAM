#!/usr/bin/env python3
"""drone_input_recorder.py OUT.json SECONDS TOPIC...   records, for each topic, stamp and content of every message (in order of arrival) for
SECONDS of simulated time from the first message; with --chain also what registration gets: per registered_scan the number of points and
the lowest line, seen from the LiDAR's own pose. Then asks the master who reads which LiDAR topic."""
import hashlib
import json
import os
import sys
import threading
from xmlrpc.client import ServerProxy

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2


def xyz(m):
    o = {f.name: f.offset for f in m.fields}
    d = np.dtype(dict(names=['x', 'y', 'z'], formats=['<f4'] * 3, offsets=[o['x'], o['y'], o['z']], itemsize=m.point_step))
    a = np.frombuffer(m.data, d, m.width * m.height)
    return np.stack([a['x'], a['y'], a['z']], 1).astype(float)


def main():
    args = [a for a in sys.argv[1:] if a != '--chain']
    chain, out, seconds, topics = '--chain' in sys.argv, args[0], float(args[1]), args[2:]
    rospy.init_node('drone_input_recorder')
    rows, first, done = {t: [] for t in topics}, [None], threading.Event()
    scans, poses = {}, {}

    def on(m, t):
        s = m.header.stamp.to_nsec()
        if first[0] is None:
            first[0] = s
        if isinstance(m, Imu):
            g, a = m.angular_velocity, m.linear_acceleration
            rows[t].append([s, m.header.frame_id, 1, repr((g.x, g.y, g.z, a.x, a.y, a.z))])
        else:
            # the values of the declared fields; bytes between them are not set by the sender and mean nothing
            size = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
            a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
            h = hashlib.sha256(repr([(f.name, f.offset, f.datatype, f.count) for f in m.fields]).encode())
            for f in m.fields:
                h.update(a[:, f.offset:f.offset + size[f.datatype] * f.count].tobytes())
            rows[t].append([s, m.header.frame_id, m.width * m.height, h.hexdigest()])
        if s - first[0] > seconds * 1e9:
            done.set()
    for t in topics:
        rospy.Subscriber(t, Imu if 'imu' in t else PointCloud2, on, callback_args=t, queue_size=5000, buff_size=1 << 26)
    if chain:
        rospy.Subscriber('/robot3/registered_scan', PointCloud2, lambda m: scans.__setitem__(m.header.stamp.to_nsec(), xyz(m)), queue_size=500, buff_size=1 << 26)
        rospy.Subscriber('/robot3/state_estimation', Odometry, lambda m: poses.__setitem__(m.header.stamp.to_nsec(), m.pose.pose), queue_size=500)
    done.wait(1500)
    result = dict(rows=rows)
    if chain:
        result['registered'] = []
        for s in sorted(set(scans) & set(poses)):
            p, q = poses[s].position, poses[s].orientation
            d = scans[s] - [p.x, p.y, p.z]
            x, y, z, w = q.x, q.y, q.z, q.w
            # component along the LiDAR's own z axis (third column of its rotation)
            up = d @ np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])
            result['registered'].append([s, len(d), float(np.degrees(np.arcsin(up / np.linalg.norm(d, axis=1))).min())])
        pub, sub, _ = ServerProxy(os.environ['ROS_MASTER_URI']).getSystemState('/x')[2]
        result['readers'] = {t: sorted(n for n in v if 'recorder' not in n) for t, v in sub}
        result['writers'] = {t: sorted(v) for t, v in pub}
    json.dump(result, open(out, 'w'))


if __name__ == '__main__':
    main()
