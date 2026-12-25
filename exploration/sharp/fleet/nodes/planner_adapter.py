#!/usr/bin/env python3
"""Simulator -> CUTE / GBPlanner inputs (MARE): robot odometry with the world origin at the rover's
start, TF world -> rover_base (-> rover_lidar), and the lidar cloud as plain xyz in rover_lidar.

The simulators publish their own TF (MARE's GNC: odom -> base_link), so the planner stack uses its own frames
(rover_base, rover_lidar) in its own TF tree. gt_odom is always ground truth (gt_topic, origin moved to the start);
odom is what the robot uses: ground truth (odom_source gt) or an estimator's base_link pose relative to its start
(e.g. /fastlio/odometry), placed in the world with the ground-truth pose at the stamp of its first message (known
start; a humanoid turns and sways while it stands, so the start pose has to be of the same time). When the estimator
tracks another body frame than base_link (FAST-LIO: the IMU), est_base_xyz is base_link's position in that frame.
lidar_xyz / lidar_quat: the lidar in base_link.

correction_source (e.g. /solid/odometry): a loop-closed version of odom_source. Its correction (corrected pose x
odom_source pose^-1 at the same stamp) is applied to every odom_source message. solid_node verifies loops (GICP)
inside its callback for 2-4 s each, so its own odometry came at 1.5 Hz instead of FAST-LIO's 10 Hz on MARE, and
the planner and follower drove on poses up to 2 m old; with the correction, odom stays at FAST-LIO's rate."""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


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
        super().__init__('planner_adapter')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.world, self.body, self.lidar = gp('world_frame', 'world'), gp('body_frame', 'rover_base'), gp('lidar_frame', 'rover_lidar')
        self.source = gp('odom_source', 'gt')
        self.corr_source = gp('correction_source', '')
        self.C = np.eye(4)                 # loop-closing correction (identity until correction_source publishes)
        self.recent = {}                   # odom_source stamp (ns) -> 4x4 pose, for matching correction messages
        self.min_range = gp('min_range', 0.3)
        lidar_xyz, lidar_q = gp('lidar_xyz', [0.0, 0.0, 0.0]), gp('lidar_quat', [0.0, 0.0, 0.0, 1.0])
        self.T_eb = np.eye(4); self.T_eb[:3, 3] = gp('est_base_xyz', [0.0, 0.0, 0.0])   # base_link in the estimator body
        self.T_be = np.linalg.inv(self.T_eb)
        self.origin, self.T0 = None, None
        self.waiting = None                # stamp (ns) of the first estimate without ground truth
        self.gt = {}                       # ground-truth stamp (ns) -> 4x4 pose in the world, until the estimator starts
        self.gt_pub = self.create_publisher(Odometry, 'gt_odom', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.pc_pub = self.create_publisher(PointCloud2, 'input_pointcloud', 2)
        self.tfb, self.stb = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        st = TransformStamped(); st.header.frame_id, st.child_frame_id = self.body, self.lidar
        st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = map(float, lidar_xyz)
        (st.transform.rotation.x, st.transform.rotation.y, st.transform.rotation.z, st.transform.rotation.w) = map(float, lidar_q)
        self.stb.sendTransform(st)
        self.create_subscription(Odometry, gp('gt_topic', '/odom'), self.on_gt, 20)
        if self.source != 'gt':
            self.create_subscription(Odometry, self.source, self.on_est, qos_profile_sensor_data)
        if self.corr_source:
            self.create_subscription(Odometry, self.corr_source, self.on_corr, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, gp('cloud_topic', '/lidar/points'), self.on_pc, qos_profile_sensor_data)

    def on_gt(self, m):
        p = m.pose.pose.position
        if self.origin is None:
            self.origin = np.array([p.x, p.y, p.z])
            self.get_logger().info(f'world origin at Unreal {self.origin.round(2).tolist()}')
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.world, self.body
        o.pose, o.twist = m.pose, m.twist
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, np.array([p.x, p.y, p.z]) - self.origin)
        self.gt_pub.publish(o)
        if self.T0 is None:
            self.gt[self.stamp_ns(m)] = self.pose_mat(o)
            if len(self.gt) > 900:          # 30 s at 30 Hz
                del self.gt[min(self.gt)]
        if self.source == 'gt':
            self.publish_robot(o)

    @staticmethod
    def pose_mat(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        M = np.eye(4); M[:3, :3] = quat_to_mat(q.x, q.y, q.z, q.w); M[:3, 3] = [p.x, p.y, p.z]
        return M

    @staticmethod
    def stamp_ns(m):
        return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec

    def on_corr(self, m):
        E = self.recent.get(self.stamp_ns(m))
        if E is not None:
            self.C = self.pose_mat(m) @ np.linalg.inv(E)

    def on_est(self, m):
        E, ns = self.pose_mat(m), self.stamp_ns(m)
        if self.T0 is None:
            near = min(self.gt, key=lambda k: abs(k - ns), default=None)
            if near is None or abs(near - ns) > 50_000_000:
                self.waiting = self.waiting or ns          # not here (yet): start with a later one
                if ns - self.waiting > 2_000_000_000:
                    self.waiting = ns
                    self.get_logger().warn(
                        'no odom yet: no ground truth within 0.05 s of the estimator (nearest: %s)' % (
                            'none' if near is None else '%.2f s off' % ((near - ns) * 1e-9)))
                return
            self.T0 = self.gt[near] @ np.linalg.inv(self.T_be @ E @ self.T_eb)
            self.gt = {}
        if self.corr_source:
            self.recent[ns] = E
            if len(self.recent) > 600:      # 60 s at 10 Hz
                for k in sorted(self.recent)[:100]:
                    del self.recent[k]
        # base_link in the world: base_link's frame at the estimator's origin -> estimator body -> estimate -> base_link.
        M = self.T0 @ self.T_be @ self.C @ E @ self.T_eb
        R, t = M[:3, :3], M[:3, 3]
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.world, self.body
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, t)
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = mat_to_quat(R)
        o.twist = m.twist
        self.publish_robot(o)

    def publish_robot(self, o):
        self.odom_pub.publish(o)
        t = TransformStamped(); t.header = o.header; t.child_frame_id = self.body
        p = o.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = o.pose.pose.orientation
        self.tfb.sendTransform(t)

    def on_pc(self, m):
        # Any PointCloud2 with float32 x y z (organized or not): keep finite points beyond min_range.
        offs = {f.name: f.offset for f in m.fields}
        raw = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
        a = np.stack([raw[:, offs[k]:offs[k] + 4].copy().view(np.float32)[:, 0] for k in ('x', 'y', 'z')], 1)
        a = a[np.isfinite(a).all(1) & (np.linalg.norm(a, axis=1) > self.min_range)]
        out = PointCloud2(height=1, width=len(a), is_bigendian=False, point_step=12, row_step=12 * len(a), is_dense=True,
                          fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                  for i, n in enumerate(('x', 'y', 'z'))], data=a.astype(np.float32).tobytes())
        out.header.stamp, out.header.frame_id = m.header.stamp, self.lidar
        self.pc_pub.publish(out)


rclpy.init(); rclpy.spin(Adapter())
