"""lio_odom_adapter.py as a node, synthetic messages: twin of the ROS 1 rostest lio_odom_adapter.test. Gravity with the
first odometry, exact scan stamps (also for a backend that truncates them), frames, twist, the pre-gravity pose held."""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

R = '/robot9'
NS = 1000000000


@launch_testing.markers.keep_alive
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_exploration', executable='lio_odom_adapter.py', name='lio_odom_adapter', namespace='robot9/fastlio',
        parameters=[{'robot': 'robot9', 'input_odometry_topic': R + '/lio_core/odometry', 'gravity_samples': 20}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


def ns(s):
    return s.sec * NS + s.nanosec


def from_sec(t):   # a stamp that went through float seconds, truncated
    return Time(sec=int(t), nanosec=int((t - int(t)) * NS))


class AdapterContract(unittest.TestCase):
    def test_gravity_first_exact_scan_stamps_and_frames(self):
        rclpy.init()
        node = rclpy.create_node('adapter_test')
        try:
            self.check(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def check(self, node):
        odoms, gravs = [], []
        node.create_subscription(Vector3Stamped, R + '/fastlio/gravity', gravs.append, 100)
        node.create_subscription(Odometry, R + '/fastlio/odometry', odoms.append, 100)
        imu = node.create_publisher(Imu, R + '/fastlio/imu', 100)
        pts = node.create_publisher(PointCloud2, R + '/fastlio/points', 10)
        odo = node.create_publisher(Odometry, R + '/lio_core/odometry', 10)

        def spin(seconds, until=lambda: False):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not until():
                rclpy.spin_once(node, timeout_sec=.01)

        spin(20, lambda: all(p.get_subscription_count() for p in (imu, pts, odo)) and
             node.count_publishers(R + '/fastlio/odometry') and node.count_publishers(R + '/fastlio/gravity'))
        spin(1)

        def pose(stamp, x):
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'camera_init', 'body'
            o.pose.pose.position.x, o.pose.pose.orientation.w = x, 1.0
            odo.publish(o)
            spin(.05)

        pose(Time(sec=50), 0.0)            # before gravity: held
        for _ in range(20):
            m = Imu()
            m.linear_acceleration.z = 9.81
            imu.publish(m)
            spin(.005)
        spin(.3)
        scans = []
        for k in range(1, 30):
            scan = Time(sec=100 + k // 10, nanosec=(k % 10) * 100000000 + 7000000)
            scans.append(ns(scan))
            c = PointCloud2()
            c.header.stamp, c.header.frame_id = scan, 'robot9/velodyne'
            pts.publish(c)
            spin(.03)
            pose(from_sec(ns(scan) * 1e-9), 0.1 * k)
        spin(5, lambda: len(odoms) >= len(scans) and len(gravs) >= len(scans))
        self.assertEqual([ns(m.header.stamp) for m in odoms], scans)
        self.assertEqual([ns(m.header.stamp) for m in gravs], scans)
        for o, g in zip(odoms, gravs):
            self.assertEqual((o.header.frame_id, o.child_frame_id, g.header.frame_id), ('camera_init', 'body', 'camera_init'))
            self.assertAlmostEqual(g.vector.z, -9.81, places=6)
        self.assertAlmostEqual(odoms[-1].twist.twist.linear.x, 1.0, places=6)   # 0.1 m per 0.1 s
