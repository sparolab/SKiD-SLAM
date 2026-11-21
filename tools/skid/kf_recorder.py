#!/usr/bin/env python3
"""Record MarsLab keyframes live (no bag): python3 kf_recorder.py OUT.npz rover rover2 rover3 [kf_dist=2.0]
Per rover: raw LiDAR scan (/<r>/lidar/points, LiDAR frame, own body removed, 0.2 m voxel) every kf_dist m of
GT travel, with the GT pose (MarsLab world); odom = GT. Read by tools/skid/eval_fused.py.
Saves every 20 keyframes and on Ctrl-C."""
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from rclpy.utilities import remove_ros_args
argv = remove_ros_args(sys.argv)
out = argv[1]
args = argv[2:]
kf_dist = float(args[-1]) if args and args[-1].replace('.', '', 1).isdigit() else 2.0
rovers = [a for a in args if not a.replace('.', '', 1).isdigit()]
LO, HI = np.array([-2.2, -1.8, -2.4]), np.array([1.4, 1.3, 0.6])   # rover body in the LiDAR frame (adapter)


def voxel(p, leaf=0.2):
    _, idx = np.unique(np.floor(p / leaf).astype(np.int64), axis=0, return_index=True)
    return p[idx]


class Rec(Node):
    def __init__(self):
        super().__init__('kf_recorder')
        self.gt = {r: None for r in rovers}
        self.last = {r: None for r in rovers}
        self.kf = {r: [] for r in rovers}
        self.count = 0
        for r in rovers:
            self.create_subscription(Odometry, f'/{r}/GT_Trajectory', lambda m, r=r: self.on_gt(r, m), 50)
            self.create_subscription(PointCloud2, f'/{r}/lidar/points', lambda m, r=r: self.on_pc(r, m),
                                     qos_profile_sensor_data)

    def on_gt(self, r, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.gt[r] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]

    def on_pc(self, r, m):
        g = self.gt[r]
        if g is None or m.point_step != 12:
            return
        xyz = np.array(g[:3])
        if self.last[r] is not None and np.linalg.norm(xyz - self.last[r]) < kf_dist:
            return
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, 3)
        a = a[np.isfinite(a).all(1)]
        a = a[~np.all((a > LO) & (a < HI), axis=1)]
        self.last[r] = xyz
        self.kf[r].append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, g, voxel(a)))
        self.count += 1
        if self.count % 20 == 0:
            self.save()

    def save(self):
        res = {}
        for r in rovers:
            k = self.kf[r]
            res[f'{r}_t'] = np.array([x[0] for x in k])
            res[f'{r}_odom'] = np.array([x[1] for x in k])
            res[f'{r}_gt'] = np.array([x[1] for x in k])
            res[f'{r}_n'] = np.array([len(x[2]) for x in k])
            res[f'{r}_pts'] = np.concatenate([x[2] for x in k]) if k else np.zeros((0, 3), np.float32)
        np.savez_compressed(out, **res)
        self.get_logger().info('saved ' + ', '.join(f'{r} {len(self.kf[r])}' for r in rovers))


rclpy.init()
n = Rec()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
n.save()
