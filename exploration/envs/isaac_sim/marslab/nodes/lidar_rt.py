#!/usr/bin/env python3
"""ROS 2 (Jazzy): MarsLab xyz LiDAR -> Velodyne-style points (x y z intensity time ring) for FAST-LIO.

Ring comes from the elevation angle (128 rows over the vertical FOV). Isaac Sim captures a
frame at one instant, so per-point time is 0; the last point gets 1 us so FAST-LIO treats the
times as given and does not synthesise a rotating-scan deskew. A cloud with a `time` field (H1: x y z time, sorted)
keeps its times."""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
class Conv(Node):
    def __init__(self):
        super().__init__('lidar_rt')
        self.rings = self.declare_parameter('rings', 128).value
        self.fov = np.radians(self.declare_parameter('vertical_fov_deg', 90.0).value)
        self.centre = np.radians(self.declare_parameter('vertical_centre_deg', 0.0).value)
        # FAST-LIO subscribes reliable; input defaults to the adapter's cloud with the rover body removed.
        self.pub = self.create_publisher(PointCloud2, self.declare_parameter('output', '/rover/lidar/points_rt').value, 10)
        self.create_subscription(PointCloud2, self.declare_parameter('input', 'input_pointcloud').value, self.cb,
                                 qos_profile_sensor_data)
        self.dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('time', '<f4'), ('ring', '<u2'), ('pad', '<u2')])
    def cb(self, m):
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)
        a = a[:, :4 if [f.name for f in m.fields][3:4] == ['time'] else 3]
        a = a[np.isfinite(a).all(1)]
        if not len(a): return
        el = np.arctan2(a[:, 2], np.hypot(a[:, 0], a[:, 1]))
        ring = np.clip(np.round((el - self.centre + self.fov / 2) / self.fov * (self.rings - 1)), 0, self.rings - 1).astype(np.uint16)
        o = np.zeros(len(a), self.dt); o['x'], o['y'], o['z'], o['ring'] = a[:, 0], a[:, 1], a[:, 2], ring
        if a.shape[1] == 4: o['time'] = a[:, 3]
        o['time'][-1] = max(o['time'][-1], 1e-6)
        out = PointCloud2(); out.header = m.header; out.height, out.width = 1, len(o)
        out.fields = [PointField(name=n, offset=off, datatype=t, count=1) for n, off, t in
                      (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('time', 16, 7), ('ring', 20, 4))]
        out.is_bigendian, out.point_step, out.row_step, out.is_dense = False, 24, 24 * len(o), True
        out.data = o.tobytes(); self.pub.publish(out)
rclpy.init(); rclpy.spin(Conv())
