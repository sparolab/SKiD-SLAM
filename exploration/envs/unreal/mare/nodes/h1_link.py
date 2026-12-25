#!/usr/bin/env python3
"""ROS side of one MARE humanoid (unreal/MAREHumanoid), in the topic layout of GNC's rovers:
  in   cmd_vel        vx, wz -> the walking policy
  out  odom           ground truth of torso_link (the robot's base_link) in GNC's world frame, 30 Hz, and TF odom -> base_link
       imu/data       accelerometer and gyro of the MuJoCo model at torso_link's imu site, 250 Hz (means of two 2 ms substeps),
                      plus white noise (acc_noise, gyro_noise)
       fallen         std_msgs/Bool, latched: true once the robot has fallen
Unreal dials `port`; every state carries its simulation time, so nothing is stamped on arrival."""
import socket
import struct
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

HEAD = struct.Struct('<4sBBHQ3d4d3f3fff')          # FStateHeader
IMU = np.dtype([('t', '<u8'), ('acc', '<f4', 3), ('gyro', '<f4', 3)])
assert HEAD.size == 104 and IMU.itemsize == 32


class Link(Node):
    def __init__(self):
        super().__init__('h1_link')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.acc_noise, self.gyro_noise = gp('acc_noise', 0.05), gp('gyro_noise', 0.005)
        self.rng = np.random.default_rng(gp('seed', 0))
        imu_xyz, lidar_xyz, lidar_quat = gp('imu_xyz', [0.0, 0.0, 0.0]), gp('lidar_xyz', [0.0, 0.0, 0.0]), gp('lidar_quat', [0.0, 0.0, 0.0, 1.0])
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.imu = self.create_publisher(Imu, 'imu/data', 200)
        self.fallen_pub = self.create_publisher(Bool, 'fallen', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.fallen = None
        self.tf, self.stf = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.stf.sendTransform([self.static('imu', imu_xyz, [0.0, 0.0, 0.0, 1.0]), self.static('lidar', lidar_xyz, lidar_quat)])
        self.conn = None
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.server = socket.create_server(('127.0.0.1', gp('port', 3003)), backlog=1)
        threading.Thread(target=self.serve, daemon=True).start()

    @staticmethod
    def static(child, xyz, quat):
        t = TransformStamped(); t.header.frame_id, t.child_frame_id = 'base_link', child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, xyz)
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = map(float, quat)
        return t

    def on_cmd(self, m):
        c = self.conn
        if c is not None:
            try:
                c.sendall(struct.pack('<4sff', b'H1CM', m.linear.x, m.angular.z))
            except OSError:
                pass

    def serve(self):
        while rclpy.ok():
            conn, _ = self.server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.get_logger().info('Unreal connected')
            self.conn, self.fallen, buf = conn, None, bytearray()
            try:
                while chunk := conn.recv(1 << 16):
                    buf += chunk
                    while len(buf) >= HEAD.size:
                        h = HEAD.unpack_from(buf)
                        if h[0] != b'H1ST' or h[1] != 1:
                            raise ValueError('not a humanoid state (is a rover connected to this port?)')
                        end = HEAD.size + h[3] * IMU.itemsize
                        if len(buf) < end:
                            break
                        self.publish(h, np.frombuffer(bytes(buf[HEAD.size:end]), IMU))
                        del buf[:end]
            except (OSError, ValueError) as e:
                self.get_logger().error(str(e))
            self.conn = None
            conn.close()
            self.get_logger().info('Unreal disconnected')

    def publish(self, h, samples):
        for s in samples:
            m = Imu()
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(int(s['t']), 1_000_000_000)
            m.header.frame_id = 'imu'
            m.orientation_covariance[0] = -1.0                   # no orientation
            a = s['acc'] + self.acc_noise * self.rng.standard_normal(3)
            g = s['gyro'] + self.gyro_noise * self.rng.standard_normal(3)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a)
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g)
            self.imu.publish(m)
        px, py, pz, qw, qx, qy, qz = h[5:12]
        o = Odometry()
        o.header.stamp.sec, o.header.stamp.nanosec = divmod(h[4], 1_000_000_000)
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        # GNC's world is (-x, y, z) of Unreal, MuJoCo's (x, -y, z): half a turn about z apart.
        p, q = o.pose.pose.position, o.pose.pose.orientation
        p.x, p.y, p.z = -px, -py, pz
        q.x, q.y, q.z, q.w = -qy, qx, qw, -qz
        t = o.twist.twist
        t.linear.x, t.linear.y, t.linear.z = h[12:15]
        t.angular.x, t.angular.y, t.angular.z = h[15:18]
        self.odom.publish(o)
        f = TransformStamped(); f.header, f.child_frame_id = o.header, 'base_link'
        f.transform.translation.x, f.transform.translation.y, f.transform.translation.z = p.x, p.y, p.z
        f.transform.rotation = q
        self.tf.sendTransform(f)
        if bool(h[2]) != self.fallen:
            self.fallen = bool(h[2])
            self.fallen_pub.publish(Bool(data=self.fallen))
            if self.fallen:
                self.get_logger().error('FELL at sim time %.2f: tilt %.0f deg, pelvis %.2f m above the ground' % (h[4] * 1e-9, h[19], h[18]))


rclpy.init()
rclpy.spin(Link())
