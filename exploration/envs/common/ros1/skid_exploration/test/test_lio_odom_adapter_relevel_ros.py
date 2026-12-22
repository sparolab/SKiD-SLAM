#!/usr/bin/env python3
"""lio_odom_adapter.py with the re-level on, as a node (rostest lio_odom_adapter_relevel.test); synthetic messages, no
Gazebo, no GT. A backend whose world is tilted 2 deg about y against the IMU's standstill frame walks 30 s: the output
keeps the contract (frames, exact scan stamps, the standstill's gravity with every odometry) and its pose is levelled."""
import json
import math
import os
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Imu, PointField
from std_msgs.msg import Header

R = '/robot8'
STATUS = '/tmp/lio_odom_adapter_relevel_test_status.jsonl'
TILT = math.radians(2.0)


class RelevelNode(unittest.TestCase):
    def test_levelled_pose_same_contract_and_a_status_line(self):
        events = []
        rospy.Subscriber(R + '/fastlio/gravity', Vector3Stamped, lambda m: events.append(('g', m)), queue_size=1000)
        rospy.Subscriber(R + '/fastlio/odometry', Odometry, lambda m: events.append(('o', m)), queue_size=1000)
        imu = rospy.Publisher(R + '/fastlio/imu', Imu, queue_size=1000)
        pts = rospy.Publisher(R + '/fastlio/points', point_cloud2.PointCloud2, queue_size=10)
        odo = rospy.Publisher(R + '/lio_core/odometry', Odometry, queue_size=10)
        end = time.monotonic() + 10
        while time.monotonic() < end and not (imu.get_num_connections() and pts.get_num_connections() and
                                              odo.get_num_connections()):
            time.sleep(.02)
        time.sleep(.5)
        fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate('xyz')]

        def sample(stamp_ms):
            m = Imu()
            m.header.stamp = rospy.Time(100 + stamp_ms // 1000, (stamp_ms % 1000) * 1000000)
            m.linear_acceleration.z = 9.81          # the body stays level: the true up is the IMU's z
            m.orientation.x = 1.0                   # a wrong orientation field: must not be read
            m.orientation.w = 0.0
            imu.publish(m)

        for k in range(20):                         # the standstill: gravity
            sample(5 * k)
            time.sleep(.002)
        time.sleep(.3)
        scans = []
        for k in range(1, 301):                     # 30 s of scans at 10 Hz, 20 IMU samples each
            for j in range(1, 21):
                sample(100 * k + 5 * (j - 20))
            time.sleep(.03)                         # the IMU reaches the adapter before the pose, as with a real backend
            scan = rospy.Time(100 + k // 10, (k % 10) * 100000000)
            scans.append(scan)
            pts.publish(point_cloud2.create_cloud(Header(stamp=scan, frame_id='robot8/velodyne'), fields, [(1, 2, 3)]))
            time.sleep(.002)
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = scan, 'camera_init', 'body'
            # the backend: body level in truth, its world tilted TILT about y; walking 0.1 m per scan along its x
            o.pose.pose.position.x = 0.1 * k * math.cos(TILT)
            o.pose.pose.position.z = -0.1 * k * math.sin(TILT)
            o.pose.pose.orientation.y = math.sin(TILT / 2)
            o.pose.pose.orientation.w = math.cos(TILT / 2)
            odo.publish(o)
            time.sleep(.004)
        time.sleep(1.0)
        odoms = [m for kind, m in events if kind == 'o']
        gravs = [m for kind, m in events if kind == 'g']
        self.assertEqual([m.header.stamp for m in odoms], scans)        # every pose, the exact scan stamps
        self.assertEqual([m.header.stamp for m in gravs], scans)
        for o, g in zip(odoms, gravs):
            self.assertEqual((o.header.frame_id, o.child_frame_id, g.header.frame_id), ('camera_init', 'body', 'camera_init'))
            self.assertAlmostEqual(g.vector.x, 0.0, places=6)           # gravity: the standstill's, never refitted
            self.assertAlmostEqual(g.vector.z, -9.81, places=6)

        def pitch(m):
            q = m.pose.pose.orientation
            return math.degrees(2 * math.atan2(q.y, q.w))

        # start: the backend's own pose (2 deg), no step; after tau (2 s) and the smoothing: level
        self.assertAlmostEqual(pitch(odoms[0]), 2.0, delta=0.15)
        steps = [abs(pitch(b) - pitch(a)) for a, b in zip(odoms[:-1], odoms[1:])]
        self.assertLess(max(steps), 0.25)       # 2 deg over 2 s = 0.1 deg per pose (two, if an IMU batch came late)
        for m in odoms[150:]:                                           # 15 s: tau and the 2 s smoothing are over
            self.assertAlmostEqual(pitch(m), 0.0, delta=0.02)
            self.assertAlmostEqual(m.pose.pose.orientation.x, 0.0, places=5)
            self.assertAlmostEqual(m.pose.pose.orientation.z, 0.0, places=5)
        # position: re-integrated increments. After the blend-in the path is level, 0.1 m per scan
        a, b = odoms[150].pose.pose.position, odoms[-1].pose.pose.position
        self.assertAlmostEqual(b.z - a.z, 0.0, delta=0.01)
        self.assertAlmostEqual(b.x - a.x, 14.9, delta=0.01)             # 149 scans
        self.assertAlmostEqual(odoms[-1].twist.twist.linear.x, 1.0, places=4)   # body-frame step / 0.1 s, unchanged
        self.assertAlmostEqual(odoms[-1].twist.twist.linear.z, 0.0, places=4)
        # the status log: a line at the start and every 10 s of odometry
        rows = [json.loads(line) for line in open(STATUS)]
        self.assertEqual([round(r['t'], 3) for r in rows], [100.1, 110.1, 120.1])      # poses at 100.1 .. 130.0 s
        self.assertLess(rows[0]['correction_deg'], 0.15)
        for r in rows[1:]:
            self.assertAlmostEqual(r['correction_deg'], 2.0, delta=0.03)
            self.assertEqual((r['weight'], r['tau_s'], r['robot'], r['held']), (1.0, 2.0, 'robot8', 0))
        self.assertGreater(rows[-1]['imu_used'], 3900)                  # 200 Hz for 20 s
        self.assertGreater(rows[-1]['ms_per_pose'], 0.0)


if __name__ == '__main__':
    if os.path.exists(STATUS):
        os.remove(STATUS)
    rospy.init_node('lio_odom_adapter_relevel')
    rostest.rosrun('skid_exploration', 'lio_odom_adapter_relevel', RelevelNode)
