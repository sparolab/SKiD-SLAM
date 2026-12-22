#!/usr/bin/env python3
"""lio_odom_adapter.py node contract (rostest lio_odom_adapter.test); synthetic messages, no Gazebo, no GT."""
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Imu, PointField
from std_msgs.msg import Header

R = '/robot9'


def from_sec(t):   # what KISS-IMU does to the scan stamp (genpy.Time.from_sec truncates)
    secs = int(t)
    return rospy.Time(secs, int((t - secs) * 1000000000))


class AdapterContract(unittest.TestCase):
    def test_gravity_first_exact_scan_stamps_and_frames(self):
        events = []
        rospy.Subscriber(R + '/fastlio/gravity', Vector3Stamped, lambda m: events.append(('g', m)), queue_size=100)
        rospy.Subscriber(R + '/fastlio/odometry', Odometry, lambda m: events.append(('o', m)), queue_size=100)
        imu = rospy.Publisher(R + '/fastlio/imu', Imu, queue_size=100)
        pts = rospy.Publisher(R + '/fastlio/points', point_cloud2.PointCloud2, queue_size=10)
        odo = rospy.Publisher(R + '/lio_core/odometry', Odometry, queue_size=10)
        end = time.monotonic() + 10
        while time.monotonic() < end and not (imu.get_num_connections() and pts.get_num_connections() and
                                              odo.get_num_connections()):
            time.sleep(.02)
        time.sleep(.5)
        fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate('xyz')]

        def pose(stamp, x):
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'camera_init', 'body'
            o.pose.pose.position.x = x
            o.pose.pose.orientation.w = 1.0
            odo.publish(o)
            time.sleep(.05)

        # odometry before gravity is held
        pose(rospy.Time(50, 0), 0.0)
        for _ in range(20):
            m = Imu()
            m.linear_acceleration.z = 9.81
            imu.publish(m)
            time.sleep(.005)
        time.sleep(.3)
        scans = []
        for k in range(1, 30):
            scan = rospy.Time(100 + k // 10, (k % 10) * 100000000 + 7000000)
            scans.append(scan)
            pts.publish(point_cloud2.create_cloud(Header(stamp=scan, frame_id='robot9/velodyne'), fields, [(1, 2, 3)]))
            time.sleep(.03)
            pose(from_sec(scan.to_sec()), 0.1 * k)
        time.sleep(.5)
        self.assertTrue(events, 'no output')
        odoms = [m for kind, m in events if kind == 'o']
        gravs = [m for kind, m in events if kind == 'g']
        # Gravity is published before the odometry of the same stamp. Two topics reach this process on two threads,
        # so their arrival order here is not the publishing order (this check failed 2 runs in 6 on a loaded
        # machine before); what a consumer can rely on is one gravity message per odometry stamp, from the first on.
        self.assertTrue(odoms and gravs, 'no output')
        self.assertEqual(gravs[0].header.stamp, odoms[0].header.stamp, 'no gravity for the first odometry')
        self.assertEqual(len(odoms), len(scans))           # the pre-gravity pose was held, none lost
        self.assertEqual([m.header.stamp for m in odoms], scans)   # exact scan stamps, also the truncated ones
        self.assertEqual([m.header.stamp for m in gravs], scans)
        for o, g in zip(odoms, gravs):
            self.assertEqual((o.header.frame_id, o.child_frame_id, g.header.frame_id), ('camera_init', 'body', 'camera_init'))
            self.assertAlmostEqual(g.vector.z, -9.81, places=6)
        self.assertAlmostEqual(odoms[-1].twist.twist.linear.x, 1.0, places=6)   # 0.1 m per 0.1 s


if __name__ == '__main__':
    rospy.init_node('lio_odom_adapter_contract')
    rostest.rosrun('skid_exploration', 'lio_odom_adapter_contract', AdapterContract)
