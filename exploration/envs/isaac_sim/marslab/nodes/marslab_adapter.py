#!/usr/bin/env python3
"""MarsLab -> GBPlanner inputs (ROS 2): odometry with the world origin at the rover's start,
TF world->Body_Chassis(+lidar_link), and the LiDAR cloud with points on the rover removed.

/gt_odom is always MarsLab ground truth (for evaluation). /odom and the TF are what the robot uses:
odom_source 'gt' copies ground truth; any other value is an Odometry topic of an estimator giving the
Body_Chassis pose relative to its start (e.g. KISS-ICP with base_frame Body_Chassis). That pose is put in the
world frame with the ground-truth pose at the stamp of its first message (known start; a humanoid turns and sways while
it stands, so the start pose has to be of the same time), so drift is the estimator's alone.

(The ROS 1 setup did this in bridge/ros1_side.py.)"""
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformBroadcaster, StaticTransformBroadcaster, TransformException


def quat_to_mat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2]); y = np.copysign(y, R[0, 2] - R[2, 0]); z = np.copysign(z, R[1, 0] - R[0, 1])
    n = np.sqrt(w * w + x * x + y * y + z * z)
    return float(x / n), float(y / n), float(z / n), float(w / n)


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
        self.source = self.declare_parameter('odom_source', 'gt').value
        # MarsLab namespace of the rover this stack drives (rover, rover2, ...). Outputs are relative
        # names, so they land in the stack's namespace (/odom etc. when launched without one).
        rover = self.declare_parameter('rover', 'rover').value
        self.T0 = None      # (t, R): world <- the estimator's origin (estimator mode)
        self.gt = {}        # ground-truth stamp (ns) -> (t, R) in the world, until the estimator starts
        self.waiting = None # stamp (ns) of the first estimate without ground truth
        self.odom_pub = self.create_publisher(Odometry, 'gt_odom', 10)
        self.robot_odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.pc_pub = self.create_publisher(PointCloud2, 'input_pointcloud', 2)
        # Jazzy's PointCloud2 transport display does not wait for delayed odometry
        # TF. Give RViz a cloud already transformed at its original sensor stamp.
        self.viz_pc_pub = self.create_publisher(PointCloud2, 'input_pointcloud_world', 2)
        self.viz_tf = Buffer()
        self.pending_viz_clouds = deque(maxlen=30)
        self.first_tf_stamp = self.last_tf_stamp = None
        self.tfb, self.stb = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        st = TransformStamped(); st.header.frame_id, st.child_frame_id = self.body, 'lidar_link'
        st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = map(float, self.lidar_xyz)
        st.transform.rotation.w = 1.0; self.stb.sendTransform(st)
        self.lidar_static_tf = st
        self.viz_tf.set_transform_static(st, 'marslab_adapter')
        self.create_subscription(Odometry, f'/{rover}/GT_Trajectory', self.on_gt, 10)
        if self.source != 'gt':
            self.create_subscription(Odometry, self.source, self.on_est, 10)
        self.create_subscription(PointCloud2, f'/{rover}/lidar/points', self.on_pc, qos_profile_sensor_data)

    def on_gt(self, m):
        p = m.pose.pose.position
        if self.origin is None:
            self.origin = (p.x, p.y, p.z)
            self.get_logger().info(f'world origin at MarsLab map {self.origin}')
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.world, self.body
        o.pose = m.pose; o.twist = m.twist
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p.x - self.origin[0], p.y - self.origin[1], p.z - self.origin[2]
        self.odom_pub.publish(o)
        if self.source != 'gt' and self.T0 is None:
            self.gt[Time.from_msg(m.header.stamp).nanoseconds] = self.pose(o)
            if len(self.gt) > 900:          # 30 s at 30 Hz
                del self.gt[min(self.gt)]
        if self.source == 'gt':
            self.publish_robot(o)

    @staticmethod
    def pose(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        return np.array([p.x, p.y, p.z]), quat_to_mat(q.x, q.y, q.z, q.w)

    def on_est(self, m):
        te, Re = self.pose(m)
        if self.T0 is None:
            ns = Time.from_msg(m.header.stamp).nanoseconds
            near = min(self.gt, key=lambda k: abs(k - ns), default=None)
            if near is None or abs(near - ns) > 50_000_000:
                self.waiting = self.waiting or ns          # not here (yet): start with a later one
                if ns - self.waiting > 2_000_000_000:
                    self.waiting = ns
                    self.get_logger().warn('no odom yet: no ground truth within 0.05 s of the estimator (nearest: %s)' % (
                        'none' if near is None else '%.2f s off' % ((near - ns) * 1e-9)))
                return
            tg, Rg = self.gt[near]
            R0 = Rg @ Re.T
            self.T0, self.gt = (tg - R0 @ te, R0), {}
        t0, R0 = self.T0
        R = R0 @ Re; t = t0 + R0 @ te
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.world, self.body
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, t)
        qx, qy, qz, qw = mat_to_quat(R)
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = qx, qy, qz, qw
        o.twist = m.twist
        self.publish_robot(o)

    def publish_robot(self, o):
        self.robot_odom_pub.publish(o)
        t = TransformStamped(); t.header = o.header; t.child_frame_id = self.body
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z)
        t.transform.rotation = o.pose.pose.orientation
        self.tfb.sendTransform(t)
        stamp = Time.from_msg(t.header.stamp).nanoseconds
        if self.last_tf_stamp is not None and stamp < self.last_tf_stamp:
            self.pending_viz_clouds.clear()
            self.viz_tf.clear()
            self.viz_tf.set_transform_static(self.lidar_static_tf, 'marslab_adapter')
            self.first_tf_stamp = None
        if self.first_tf_stamp is None:
            self.first_tf_stamp = stamp
        self.last_tf_stamp = stamp
        self.viz_tf.set_transform(t, 'marslab_adapter')
        self.publish_viz_clouds()

    def on_pc(self, m):
        if m.point_step in (12, 16) and m.height == 1:   # xyz, or xyz + time (H1)
            a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)
            a = a[~np.all((a[:, :3] > self.lo) & (a[:, :3] < self.hi), axis=1)]
            m.width, m.row_step, m.data = len(a), m.point_step * len(a), a.tobytes()
        self.pc_pub.publish(m)
        self.pending_viz_clouds.append(m)
        self.publish_viz_clouds()

    def publish_viz_clouds(self):
        while self.pending_viz_clouds and self.first_tf_stamp is not None:
            m = self.pending_viz_clouds[0]
            stamp = Time.from_msg(m.header.stamp)
            if stamp.nanoseconds < self.first_tf_stamp:
                self.pending_viz_clouds.popleft()
                continue
            try:
                tr = self.viz_tf.lookup_transform(self.world, m.header.frame_id, stamp)
            except TransformException:
                return  # keep the cloud until the matching odometry arrives
            self.pending_viz_clouds.popleft()
            # MarsLab publishes unorganised XYZ float32 clouds.
            if m.point_step not in (12, 16) or m.height != 1 or m.is_bigendian:
                continue
            a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
            q, t = tr.transform.rotation, tr.transform.translation
            world = (a @ quat_to_mat(q.x, q.y, q.z, q.w).T + [t.x, t.y, t.z]).astype(np.float32)
            fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z'))]
            self.viz_pc_pub.publish(PointCloud2(
                header=Header(stamp=m.header.stamp, frame_id=self.world),
                height=1, width=len(world), fields=fields, is_bigendian=False,
                point_step=12, row_step=12 * len(world), is_dense=m.is_dense,
                data=world.tobytes()))


rclpy.init(); rclpy.spin(Adapter())
