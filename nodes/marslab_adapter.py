#!/usr/bin/env python3
"""MarsLab -> GBPlanner inputs (ROS 2): GT odometry with the world origin at the rover's start,
TF world->Body_Chassis(+lidar_link), and the LiDAR cloud with points on the rover removed.

(The ROS 1 setup did this in bridge/ros1_side.py.)"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class Adapter(Node):
    def __init__(self):
        super().__init__('marslab_adapter')
        self.world = self.declare_parameter('world_frame', 'world').value
        self.body = self.declare_parameter('body_frame', 'Body_Chassis').value
        self.lidar_xyz = self.declare_parameter('lidar_xyz', [0.45, 0.25, 2.2]).value
        # Points on the rover itself, as a box in the lidar frame.
        self.lo = np.array(self.declare_parameter('self_box_lo', [-2.2, -1.8, -2.4]).value)
        self.hi = np.array(self.declare_parameter('self_box_hi', [1.4, 1.3, 0.6]).value)
        self.origin = None
        self.odom_pub = self.create_publisher(Odometry, '/gt_odom', 10)
        self.pc_pub = self.create_publisher(PointCloud2, '/input_pointcloud', 2)
        self.tfb, self.stb = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        st = TransformStamped(); st.header.frame_id, st.child_frame_id = self.body, 'lidar_link'
        st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = map(float, self.lidar_xyz)
        st.transform.rotation.w = 1.0; self.stb.sendTransform(st)
        self.create_subscription(Odometry, '/rover/GT_Trajectory', self.on_gt, 10)
        self.create_subscription(PointCloud2, '/rover/lidar/points', self.on_pc, qos_profile_sensor_data)

    def on_gt(self, m):
        p = m.pose.pose.position
        if self.origin is None:
            self.origin = (p.x, p.y, p.z)
            self.get_logger().info(f'world origin at MarsLab map {self.origin}')
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.world, self.body
        o.pose = m.pose; o.twist = m.twist
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p.x - self.origin[0], p.y - self.origin[1], p.z - self.origin[2]
        self.odom_pub.publish(o)
        t = TransformStamped(); t.header = o.header; t.child_frame_id = self.body
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z)
        t.transform.rotation = o.pose.pose.orientation
        self.tfb.sendTransform(t)

    def on_pc(self, m):
        if m.point_step == 12 and m.height == 1:
            a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, 3)
            a = a[~np.all((a > self.lo) & (a < self.hi), axis=1)]
            m.width, m.row_step, m.data = len(a), 12 * len(a), a.tobytes()
        self.pc_pub.publish(m)


rclpy.init(); rclpy.spin(Adapter())
