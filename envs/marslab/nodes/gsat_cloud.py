#!/usr/bin/env python3
"""ROS 2 (Jazzy): adapter cloud (lidar_link, rover body removed) -> Body_Chassis frame, cropped, for GSAT.

GSAT stores each scan with the robot pose and later projects the future trajectory into the scan, so the
cloud must be in the frame the odometry describes (Body_Chassis), and its z range is about +-2 m around it.
The MarsLab LiDAR (360 deg, perseverance_lidar.patch) captures a frame at 30 Hz, so one message is one scan."""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class GsatCloud(Node):
    def __init__(self):
        super().__init__('gsat_cloud')
        self.offset = np.array(self.declare_parameter('lidar_xyz', [0.45, 0.25, 2.2]).value, np.float32)
        self.frame = self.declare_parameter('body_frame', 'Body_Chassis').value
        self.r = self.declare_parameter('crop_xy', 15.0).value
        self.pub = self.create_publisher(PointCloud2, 'gsat/points', 10)   # relative: in the stack namespace
        self.create_subscription(PointCloud2, self.declare_parameter('input', 'input_pointcloud').value, self.cb,
                                 qos_profile_sensor_data)

    def cb(self, m):
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
        a = a[np.isfinite(a).all(1)] + self.offset
        a = np.ascontiguousarray(a[(np.abs(a[:, 0]) < self.r) & (np.abs(a[:, 1]) < self.r)])
        out = PointCloud2(); out.header = m.header; out.header.frame_id = self.frame
        out.height, out.width = 1, len(a)
        out.fields = [PointField(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate('xyz')]
        out.is_bigendian, out.point_step, out.row_step, out.is_dense = False, 12, 12 * len(a), True
        out.data = a.tobytes(); self.pub.publish(out)


rclpy.init(); rclpy.spin(GsatCloud())
