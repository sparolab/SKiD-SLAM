"""bievr_odom_relay.py as a node, synthetic messages, no BIEVR-LIO: twin of the ROS 1 rostest bievr_odom_relay.test. This
test stands in for process_topics, also in advertising its pose topic (transient_local) only with the first pose.
Checked: the timed cloud, the poses on the exact scan stamps relative to the first one, and that a start without a pose or
on a moving robot ends the process with exit code 3 and its EVENT line."""
import array
import math
import os
import subprocess
import sys
import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation as Rot
from sensor_msgs.msg import Imu, PointCloud2, PointField

NS = 1000000000
G = 9.8
R0 = Rot.from_euler('xyz', [1.4, -0.9, 0.0], degrees=True)     # the standing robot's attitude
FIELDS = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
          for n, o in (('x', 0), ('y', 4), ('z', 8), ('intensity', 16))]
LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])


def stamp(ms):
    return Time(sec=100 + ms // 1000, nanosec=(ms % 1000) * 1000000)


def ns(s):
    return s.sec * NS + s.nanosec


def cloud(ms, robot, n=50):
    raw = np.zeros((n, 32), dtype=np.uint8)                     # PCL PointXYZI layout, as fastlio_cloud_filter
    xyz = (np.arange(3 * n, dtype=np.float32).reshape(n, 3) + ms) * 0.01
    raw[:, :12] = xyz.view(np.uint8).reshape(n, 12)
    raw[:, 16:20] = np.full(n, 3.5, np.float32).view(np.uint8).reshape(n, 4)
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp(ms), robot + '/velodyne'
    m.height, m.width, m.fields, m.point_step, m.row_step = 1, n, FIELDS, 32, 32 * n
    m.is_dense, m.data = True, array.array('B', raw.tobytes())
    return m, xyz


def imu_sample(ms, gyro=(0.0, 0.0, 0.0), extra=(0.0, 0.0, 0.0)):
    m = Imu()
    m.header.stamp = stamp(ms)
    f = R0.inv().apply([0.0, 0.0, G]) + np.asarray(extra)
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in f)
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
    m.orientation.x, m.orientation.w = 1.0, 0.0                 # a wrong orientation field: must not be read
    return m


def world_pose(k):
    Rk = R0 * Rot.from_euler('zyx', [3.0 * k, 0.4 * math.sin(k), 0.3 * math.cos(k)], degrees=True)
    return np.array([0.02, -0.01, 0.0]) + np.array([0.05 * k, 0.01 * k * k / 10.0, 0.002 * k]), Rk


def odometry(when, P, rot):
    o = Odometry()
    o.header.stamp, o.header.frame_id, o.child_frame_id = when, 'bievr_world', 'bievr_imu'
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(v) for v in P)
    q = o.pose.pose.orientation
    q.x, q.y, q.z, q.w = (float(v) for v in rot.as_quat())
    return o


class Relay:
    """The node as a process of its own, and this test's side of its topics."""

    def __init__(self, robot, *params):
        exe = os.path.join(get_package_prefix('skid_exploration'), 'lib', 'skid_exploration', 'bievr_odom_relay.py')
        argv = [sys.executable, exe, '--ros-args', '-p', 'robot:=' + robot]
        for p in params:
            argv += ['-p', p]
        self.R = '/' + robot
        self.proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.lines = []
        self.reader = threading.Thread(target=lambda: self.lines.extend(self.proc.stdout), daemon=True)
        self.reader.start()
        rclpy.init()
        self.node = rclpy.create_node('relay_test')
        self.timed, self.out, self.on_timed = [], [], lambda m: None
        self.node.create_subscription(PointCloud2, self.R + '/lio_core/points_timed', self._timed, 100)
        self.node.create_subscription(Odometry, self.R + '/lio_core/odometry', self.out.append, 100)
        self.imu = self.node.create_publisher(Imu, self.R + '/fastlio/imu', 1000)
        self.pts = self.node.create_publisher(PointCloud2, self.R + '/fastlio/points', 50)
        self.odo = None
        self.spin(20, lambda: self.imu.get_subscription_count() and self.pts.get_subscription_count() and
                  self.node.count_publishers(self.R + '/lio_core/odometry'))
        self.spin(1)

    def _timed(self, m):
        self.timed.append(m)
        self.on_timed(m)

    def pose(self, o):
        if self.odo is None:   # as BIEVR-LIO's publisher: advertised with the first pose
            self.odo = self.node.create_publisher(Odometry, self.R + '/lio_core/bievr_lio/odom', LATCHED)
        self.odo.publish(o)

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(self.node, timeout_sec=.01)

    def close(self):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait()
        self.reader.join(5)
        self.node.destroy_node()
        rclpy.shutdown()
        return ''.join(self.lines)


class BievrRelayNode(unittest.TestCase):
    def test_timed_cloud_and_backend_output(self):
        r = Relay('robot8')
        answered, sent = {}, {}

        def answer(m):
            if len(r.timed) >= 3:                               # process_topics initialises over the first two scans
                k = len(r.timed) - 3
                answered[ns(m.header.stamp)] = k
                r.pose(odometry(m.header.stamp, *world_pose(k)))
        r.on_timed = answer
        try:
            for k in range(1, 41):                              # 4 s of scans at 10 Hz, 20 IMU samples before each
                for j in range(1, 21):
                    r.imu.publish(imu_sample(100 * k + 5 * (j - 20)))
                r.spin(.03)
                m, xyz = cloud(100 * k, 'robot8')
                sent[ns(m.header.stamp)] = xyz
                r.pts.publish(m)
                r.spin(.03)
            r.spin(10, lambda: len(r.out) >= 38)
        finally:
            text = r.close()
        self.assertIn('EVENT bievr_init_ok', text)
        self.assertEqual(len(r.timed), 40)
        for m in r.timed:
            self.assertEqual(m.header.frame_id, 'robot8/velodyne')
            self.assertEqual([(f.name, f.offset, f.datatype, f.count) for f in m.fields],
                             [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), ('intensity', 16, 7, 1), ('time', 32, 7, 1)])
            self.assertEqual((m.point_step, m.row_step, m.width, m.height), (36, 36 * 50, 50, 1))
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(50, 36)
            self.assertTrue(np.array_equal(raw[:, :12].copy().view(np.float32).reshape(50, 3), sent[ns(m.header.stamp)]))
            self.assertTrue(np.all(raw[:, 32:36] == 0))
        self.assertEqual([ns(o.header.stamp) for o in r.out], sorted(answered))   # the first pose too: 38
        self.assertEqual(len(r.out), 38)
        P0, R0w = world_pose(0)
        for o in r.out:
            self.assertEqual((o.header.frame_id, o.child_frame_id), ('camera_init', 'body'))
            Pk, Rk = world_pose(answered[ns(o.header.stamp)])
            p, q = o.pose.pose.position, o.pose.pose.orientation
            self.assertTrue(np.allclose([p.x, p.y, p.z], R0w.inv().apply(Pk - P0), atol=1e-9))
            got = Rot.from_quat([q.x, q.y, q.z, q.w])
            self.assertLess(np.linalg.norm((got.inv() * (R0w.inv() * Rk)).as_rotvec()), 1e-9)

    def test_no_pose_ends_the_process_with_code_3_and_the_timeout_event(self):
        r = Relay('robot7', 'init_timeout_s:=0.5')
        try:
            for k in range(1, 16):                              # 1.5 s of scans, never a pose
                r.pts.publish(cloud(100 * k, 'robot7')[0])
                r.spin(.05)
            r.spin(15, lambda: r.proc.poll() is not None)
            code, relayed = r.proc.poll(), len(r.timed)
        finally:
            text = r.close()
        self.assertEqual(code, 3, text)
        self.assertIn('EVENT bievr_init_timeout', text)
        self.assertIn('no pose from BIEVR-LIO', text)
        self.assertNotIn('EVENT bievr_init_ok', text)
        self.assertGreaterEqual(relayed, 5)                     # the scans were relayed while it waited

    def test_a_moving_start_ends_the_process_with_code_3_and_publishes_nothing(self):
        r = Relay('robot6')
        try:
            rng = np.random.default_rng(2)
            for k in range(1, 4):
                for j in range(1, 21):
                    r.imu.publish(imu_sample(100 * k + 5 * (j - 20), gyro=rng.normal(0, 0.4, 3),
                                             extra=rng.normal(0, 1.0, 3)))
                r.spin(.05)
                r.pts.publish(cloud(100 * k, 'robot6')[0])
                r.spin(.05)
            r.pose(odometry(stamp(300), [0.0, 0.0, 0.0], R0))
            r.spin(15, lambda: r.proc.poll() is not None)
            code = r.proc.poll()
        finally:
            text = r.close()
        self.assertEqual(code, 3, text)
        self.assertIn('EVENT bievr_init_not_standstill (moving)', text)
        self.assertNotIn('EVENT bievr_init_ok', text)
        self.assertEqual(r.out, [])
