# The adapter started by launch/adapter.launch.py (robot1, descriptor solid): after a pose reference status, synthetic
# synchronized cloud + odometry pairs become keyframe descriptors on /robot1/commergepp/descriptors_out, and a scan
# request on /robot1/skid/scan_req for one of them is served on /robot1/skid/scan_resp.
import math
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from skid_msgs.msg import CommergeDescriptor, CommergeScanRequest, CommergeScanResponse, PoseReferenceStatus
from std_msgs.msg import Header

ROBOT = 'robot1'


@pytest.mark.launch_test
def generate_test_description():
    adapter = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('skid_keyframe'), 'launch', 'adapter.launch.py')),
        launch_arguments={'robot': ROBOT, 'descriptor': 'solid'}.items())
    return launch.LaunchDescription([adapter, launch_testing.actions.ReadyToTest()])


def stamp(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def scan_points():
    # 16 rings at -15..15 deg, 360 azimuths, range varying with azimuth (a non-trivial SOLiD descriptor)
    points = []
    for ring in range(16):
        el = math.radians(-15.0 + 2.0 * ring)
        for k in range(360):
            az = math.radians(k)
            r = 8.0 + 4.0 * math.sin(3.0 * az)
            points.append((r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el)))
    return points


class TestAdapter(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_skid_keyframe_adapter')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_descriptors_and_scan(self, proc_output):
        node = self.node
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        status_pub = node.create_publisher(PoseReferenceStatus, f'/{ROBOT}/pose_reference_status', latched)
        cloud_pub = node.create_publisher(PointCloud2, f'/{ROBOT}/registered_scan', 5)
        odom_pub = node.create_publisher(Odometry, f'/{ROBOT}/state_estimation', 30)
        request_pub = node.create_publisher(CommergeScanRequest, f'/{ROBOT}/skid/scan_req', 100)
        descriptors, responses = [], []
        node.create_subscription(CommergeDescriptor, f'/{ROBOT}/commergepp/descriptors_out', descriptors.append, 100)
        node.create_subscription(CommergeScanResponse, f'/{ROBOT}/skid/scan_resp', responses.append, 20)

        now_ns = node.get_clock().now().nanoseconds
        base_ns = now_ns - 100_000_000_000  # every stamp is in the past, as the adapter requires
        origin = stamp(base_ns - 1_000_000_000)
        status = PoseReferenceStatus()
        status.header.frame_id = f'{ROBOT}/map'
        status.robot_id = ROBOT
        status.pose_reference_mode = 'local_origin'
        status.local_map_frame = f'{ROBOT}/map'
        status.global_pose_available = False
        status.origin_initialized = True
        status.origin_epoch = 1
        status.origin_source_stamp = origin
        status_pub.publish(status)

        points = scan_points()
        sent = {}
        deadline = time.time() + 60.0
        i = 0
        while len(descriptors) < 2 and time.time() < deadline:
            t = stamp(base_ns + i * 1_500_000_000)
            header = Header(stamp=t, frame_id=f'{ROBOT}/map')
            odom = Odometry(header=header, child_frame_id=f'{ROBOT}/velodyne')
            odom.pose.pose.orientation.w = 1.0
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
            odom_pub.publish(odom)
            sent[(t.sec, t.nanosec)] = i
            i += 1
            end = time.time() + 0.5
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        self.assertGreaterEqual(len(descriptors), 2, 'no keyframe descriptors from the adapter')

        for k, d in enumerate(descriptors[:2]):
            self.assertEqual(d.robot_id, ROBOT)
            self.assertEqual(d.keyframe_id, k + 1)
            self.assertEqual(d.pose_reference_mode, 'local_origin')
            self.assertEqual(d.origin_epoch, 1)
            self.assertEqual(d.origin_source_stamp, origin)
            self.assertEqual(d.source_stamp, d.header.stamp)
            self.assertIn((d.source_stamp.sec, d.source_stamp.nanosec), sent)
            self.assertEqual(d.header.frame_id, f'{ROBOT}/map')
            self.assertEqual(d.local_map_frame, f'{ROBOT}/map')
            self.assertEqual(d.sensor_frame, f'{ROBOT}/velodyne')
            self.assertEqual(d.descriptor_backend, 'solid_official_v2')
            self.assertEqual(d.submap_scan_count, 1)
            self.assertEqual(d.point_count, len(points))
            self.assertGreater(d.cached_scan_bytes, 0)
            self.assertEqual(len(d.solid_range), 40)
            self.assertEqual(len(d.solid_angle), 60)
            self.assertGreater(sum(x * x for x in d.solid_range), 0.0)
            self.assertEqual(len(d.inlier_tokens), 0)
            self.assertEqual(len(d.scan_context), 0)
        # keyframe period 1 s: consecutive keyframes are at least 1 s apart
        a, b = descriptors[0].source_stamp, descriptors[1].source_stamp
        self.assertGreaterEqual((b.sec - a.sec) + 1e-9 * (b.nanosec - a.nanosec), 1.0)

        d = descriptors[0]
        q = CommergeScanRequest()
        q.header.stamp = node.get_clock().now().to_msg()
        q.header.frame_id = d.local_map_frame
        q.request_id = 7
        q.target_robot_id = ROBOT
        q.target_keyframe_id = d.keyframe_id
        q.target_source_stamp = d.source_stamp
        q.target_map_frame = d.local_map_frame
        q.target_sensor_frame = d.sensor_frame
        q.target_origin_epoch = d.origin_epoch
        q.target_origin_source_stamp = d.origin_source_stamp
        q.target_pose_reference_mode = d.pose_reference_mode
        deadline = time.time() + 20.0
        while not any(r.request_id == 7 for r in responses) and time.time() < deadline:
            request_pub.publish(q)
            end = time.time() + 0.5
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        served = [r for r in responses if r.request_id == 7]
        self.assertTrue(served, 'scan request not answered')
        r = served[0]
        self.assertTrue(r.available, r.failure_reason)
        self.assertEqual(r.keyframe_id, d.keyframe_id)
        self.assertEqual(r.source_stamp, d.source_stamp)
        self.assertEqual(r.cloud.header.frame_id, f'{ROBOT}/velodyne')
        self.assertEqual(r.point_count, d.point_count)
        self.assertEqual(r.serialized_bytes, d.cached_scan_bytes)
        self.assertEqual(r.cloud.width * r.cloud.height, d.point_count)


@launch_testing.post_shutdown_test()
class TestAdapterShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
