#!/usr/bin/env python3
"""bievr_odom_relay.py as a node (rostest bievr_odom_relay.test); synthetic messages, no Gazebo, no GT, no BIEVR-LIO:
the test stands in for process_topics (it answers each timed cloud from the third on with a pose in a gravity-aligned
world whose first pose carries the start tilt). Checked: the timed cloud (same header and points, a zero float32
`time` field), the backend output (camera_init -> body, first pose identity, exact scan stamps, one per scan), and
that a start without a pose or on a moving robot ends the process with exit code 3 and its EVENT line."""
import math
import os
import subprocess
import sys
import threading
import time
import unittest

import numpy as np
import rospy
import rostest
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as Rot
from sensor_msgs.msg import Imu, PointCloud2, PointField

SCRIPT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'scripts', 'odometry', 'bievr_odom_relay.py')
G = 9.8
R0 = Rot.from_euler('xyz', [1.4, -0.9, 0.0], degrees=True)     # the standing robot's attitude
FIELDS = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
          PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 16, PointField.FLOAT32, 1)]


def stamp(ms):
    return rospy.Time(100 + ms // 1000, (ms % 1000) * 1000000)


def cloud(ms, robot, n=50):
    raw = np.zeros((n, 32), dtype=np.uint8)                     # PCL PointXYZI layout, as fastlio_cloud_filter
    xyz = (np.arange(3 * n, dtype=np.float32).reshape(n, 3) + ms) * 0.01
    raw[:, :12] = xyz.view(np.uint8).reshape(n, 12)
    raw[:, 16:20] = np.full(n, 3.5, np.float32).view(np.uint8).reshape(n, 4)
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp(ms), robot + '/velodyne'
    m.height, m.width, m.fields, m.point_step, m.row_step = 1, n, FIELDS, 32, 32 * n
    m.is_dense, m.data = True, raw.tobytes()
    return m, xyz


def imu_sample(ms, gyro=(0.0, 0.0, 0.0), extra=(0.0, 0.0, 0.0)):
    m = Imu()
    m.header.stamp = stamp(ms)
    f = R0.inv().apply([0.0, 0.0, G]) + np.asarray(extra)
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = f
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
    m.orientation.x, m.orientation.w = 1.0, 0.0                 # a wrong orientation field: must not be read
    return m


def world_pose(k):
    """process_topics' pose k (k = 0 at its first pose): the robot walks and turns; world = gravity-aligned."""
    Rk = R0 * Rot.from_euler('zyx', [3.0 * k, 0.4 * math.sin(k), 0.3 * math.cos(k)], degrees=True)
    Pk = np.array([0.02, -0.01, 0.0]) + np.array([0.05 * k, 0.01 * k * k / 10.0, 0.002 * k])
    return Pk, Rk


def wait_connected(pubs, seconds=10):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not all(p.get_num_connections() for p in pubs):
        time.sleep(.02)
    time.sleep(.5)


class BievrRelayNode(unittest.TestCase):
    def test_timed_cloud_and_backend_output(self):
        R = '/robot8'
        timed, out = [], []
        answered = {}
        odo = rospy.Publisher(R + '/lio_core/bievr_lio/odom', Odometry, queue_size=100)
        scan_count = [0]

        def on_timed(m):
            timed.append(m)
            scan_count[0] += 1
            if scan_count[0] < 3:                               # process_topics initialises over the first two scans
                return
            k = scan_count[0] - 3
            P, Rw = world_pose(k)
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, 'bievr_world', 'bievr_imu'
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = P
            q = Rw.as_quat()
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = q
            answered[m.header.stamp.to_nsec()] = k
            odo.publish(o)

        rospy.Subscriber(R + '/lio_core/points_timed', PointCloud2, on_timed, queue_size=100)
        rospy.Subscriber(R + '/lio_core/odometry', Odometry, out.append, queue_size=100)
        imu = rospy.Publisher(R + '/fastlio/imu', Imu, queue_size=1000)
        pts = rospy.Publisher(R + '/fastlio/points', PointCloud2, queue_size=10)
        wait_connected([imu, pts, odo])
        sent = {}
        for k in range(1, 41):                                  # 4 s of scans at 10 Hz, 20 IMU samples before each
            for j in range(1, 21):
                imu.publish(imu_sample(100 * k + 5 * (j - 20)))
            time.sleep(.03)
            m, xyz = cloud(100 * k, 'robot8')
            sent[m.header.stamp.to_nsec()] = xyz
            pts.publish(m)
            time.sleep(.03)
        end = time.monotonic() + 10
        while time.monotonic() < end and len(out) < 38:
            time.sleep(.05)
        # the timed cloud: every scan, same header and points, a zero float32 time field after the old point
        self.assertEqual(len(timed), 40)
        for m in timed:
            self.assertEqual(m.header.frame_id, 'robot8/velodyne')
            self.assertEqual([(f.name, f.offset, f.datatype, f.count) for f in m.fields],
                             [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), ('intensity', 16, 7, 1),
                              ('time', 32, 7, 1)])
            self.assertEqual((m.point_step, m.row_step, m.width, m.height), (36, 36 * 50, 50, 1))
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(50, 36)
            self.assertTrue(np.array_equal(raw[:, :12].copy().view(np.float32).reshape(50, 3),
                                           sent[m.header.stamp.to_nsec()]))
            self.assertTrue(np.all(raw[:, 16:20].copy().view(np.float32) == 3.5))
            self.assertTrue(np.all(raw[:, 32:36] == 0))
        # the backend output: one pose per answered scan, on its stamp, relative to the first pose
        self.assertEqual(len(out), 38)
        stamps = [o.header.stamp.to_nsec() for o in out]
        self.assertEqual(stamps, sorted(answered))
        self.assertEqual(stamps[0], stamp(300).to_nsec())
        P0, R0w = world_pose(0)
        for o in out:
            self.assertEqual((o.header.frame_id, o.child_frame_id), ('camera_init', 'body'))
            k = answered[o.header.stamp.to_nsec()]
            Pk, Rk = world_pose(k)
            p, q = o.pose.pose.position, o.pose.pose.orientation
            self.assertTrue(np.allclose([p.x, p.y, p.z], R0w.inv().apply(Pk - P0), atol=1e-9))
            got = Rot.from_quat([q.x, q.y, q.z, q.w])
            self.assertLess(np.linalg.norm((got.inv() * (R0w.inv() * Rk)).as_rotvec()), 1e-9)
        p, q = out[0].pose.pose.position, out[0].pose.pose.orientation
        self.assertTrue(np.allclose([p.x, p.y, p.z, q.x, q.y, q.z], 0.0, atol=1e-12) and abs(abs(q.w) - 1) < 1e-12)

    def run_relay(self, robot, extra, feed):
        proc = subprocess.Popen([sys.executable, SCRIPT, '__name:=bievr_odom_relay_' + robot, '_robot:=' + robot] +
                                extra, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        lines = []
        reader = threading.Thread(target=lambda: lines.extend(proc.stdout), daemon=True)
        reader.start()
        try:
            feed('/' + robot, proc)
            proc.wait(timeout=20)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        reader.join(5)
        return proc.returncode, ''.join(lines)

    def test_no_pose_ends_the_process_with_code_3_and_the_timeout_event(self):
        def feed(R, proc):
            pts = rospy.Publisher(R + '/fastlio/points', PointCloud2, queue_size=10)
            timed = []
            rospy.Subscriber(R + '/lio_core/points_timed', PointCloud2, timed.append, queue_size=100)
            wait_connected([pts])
            for k in range(1, 16):                              # 1.5 s of scans, never a pose
                if proc.poll() is not None:
                    break
                pts.publish(cloud(100 * k, R[1:])[0])
                time.sleep(.05)
            self.timed_before_failure = len(timed)

        code, text = self.run_relay('robot9', ['_init_timeout_s:=0.5'], feed)
        self.assertEqual(code, 3, text)
        self.assertIn('EVENT bievr_init_timeout', text)
        self.assertIn('no pose from BIEVR-LIO', text)
        self.assertNotIn('EVENT bievr_init_ok', text)
        self.assertGreaterEqual(self.timed_before_failure, 5)   # the scans were relayed while it waited

    def test_a_moving_start_ends_the_process_with_code_3_and_publishes_nothing(self):
        out = []

        def feed(R, proc):
            rospy.Subscriber(R + '/lio_core/odometry', Odometry, out.append, queue_size=100)
            imu = rospy.Publisher(R + '/fastlio/imu', Imu, queue_size=1000)
            pts = rospy.Publisher(R + '/fastlio/points', PointCloud2, queue_size=10)
            odo = rospy.Publisher(R + '/lio_core/bievr_lio/odom', Odometry, queue_size=10)
            wait_connected([imu, pts, odo])
            rng = np.random.default_rng(2)
            for k in range(1, 4):
                for j in range(1, 21):
                    imu.publish(imu_sample(100 * k + 5 * (j - 20), gyro=rng.normal(0, 0.4, 3),
                                           extra=rng.normal(0, 1.0, 3)))
                time.sleep(.05)
                pts.publish(cloud(100 * k, R[1:])[0])
                time.sleep(.05)
            o = Odometry()
            o.header.stamp = stamp(300)
            q = R0.as_quat()
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = q
            odo.publish(o)

        code, text = self.run_relay('robot7', [], feed)
        self.assertEqual(code, 3, text)
        self.assertIn('EVENT bievr_init_not_standstill (moving)', text)
        self.assertNotIn('EVENT bievr_init_ok', text)
        self.assertEqual(out, [])


if __name__ == '__main__':
    rospy.init_node('test_bievr_odom_relay')
    rostest.rosrun('skid_exploration', 'bievr_odom_relay', BievrRelayNode)
