#!/usr/bin/env python3
"""Lidar points of every robot at their true places, for tools/rocks_seen.py (what has been seen of the scene's rocks).

  python3 scan_rec.py OUT_DIR NS=x,y,z[,qx,qy,qz,qw] [NS=...]      one entry per robot, robot 1 first: its stack's namespace ("." for none)
                                                                   and its lidar in the body of gt_odom
Every PERIOD (2) s of sim time per robot: input_pointcloud with the ground-truth pose at its stamp (gt_odom, interpolated), points
within 15 m, one per 0.1 m voxel, in the frame of gt_odom (origin at that robot's start, axes of the scene).
OUT_DIR/<ns>_<t>.npz: t, position, points (float32)."""
import os
import signal
import sys

import numpy as np
import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

PERIOD, RANGE, VOXEL = 2.0, 15.0, 0.1


def rotation(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Robot:
    def __init__(self, node, out, ns, lidar):
        self.out, self.name, self.lidar, self.R = out, ns.strip('/.') or 'root', np.array(lidar[:3]), rotation(lidar[3:7] if len(lidar) > 3 else [0, 0, 0, 1])
        self.gt, self.waiting, self.last, self.n = [], [], -1e9, 0
        p = '' if ns in ('', '.') else '/' + ns.strip('/') + '/'
        node.create_subscription(Odometry, (p or '/') + 'gt_odom', self.on_gt, 50)
        node.create_subscription(PointCloud2, (p or '/') + 'input_pointcloud', self.on_cloud, qos_profile_sensor_data)

    def on_gt(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.gt.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        self.gt = self.gt[-200:]
        while self.waiting and self.gt[-1][0] >= self.waiting[0][0]:
            self.save(*self.waiting.pop(0))

    def on_cloud(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if t - self.last < PERIOD:
            return
        self.last = t
        a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)[:, :12].copy().view(np.float32)
        self.waiting.append((t, a[np.isfinite(a).all(1)].astype(np.float64)))
        self.waiting = self.waiting[-20:]

    def save(self, t, a):
        g = np.array(self.gt)
        k = int(np.searchsorted(g[:, 0], t))
        if k == 0 and g[0, 0] - t > 0.05:
            return
        lo, hi = g[max(k - 1, 0)], g[k]
        u = 0.0 if hi[0] == lo[0] else (t - lo[0]) / (hi[0] - lo[0])
        q = lo[4:] * (1 - u) + hi[4:] * u * np.sign(lo[4:] @ hi[4:])
        p = lo[1:4] * (1 - u) + hi[1:4] * u
        w = a @ self.R.T + self.lidar
        w = w[np.hypot(w[:, 0], w[:, 1]) < RANGE] @ rotation(q).T + p
        w = w[np.unique(np.floor(w / VOXEL).astype(np.int64), axis=0, return_index=True)[1]]
        np.savez_compressed('%s/%s_%08.2f.npz' % (self.out, self.name, t), t=t, position=p, points=w.astype(np.float32))
        self.n += 1


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    n = Node('scan_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
    robots = [Robot(n, out, a.split('=')[0], [float(v) for v in a.split('=')[1].split(',')]) for a in sys.argv[2:]]
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))      # end on both
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    print('scans saved:', {r.name: r.n for r in robots})


if __name__ == '__main__':
    main()
