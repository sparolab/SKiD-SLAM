# shared_solid and descriptor_voxel_m (SKID_MATCHER=solid), as in the ROS 1 adapter.launch and adapter.
#
# robot2: launch/adapter.launch.py with lidar_type:=avia and shared_solid:=1 (roslaunch takes 1 as true; true itself
#         is in the value test below). It must start with solid::Config's geometry (32 bins, -24.8..2 deg, 3..80 m)
#         and not the Avia's, and with descriptor_voxel_m 0.5.
# robot3: the adapter with the same geometry given as parameters, one scan per keyframe, descriptor_voxel_m 0.5.
# robot4: as robot3 with descriptor_voxel_m 0 (the default).
# robot5: descriptor_voxel_m -1: the node must refuse to start, with exit code 1 and the ROS 1 message.
# robot3 gets a dense scan; robot4 gets once the same scan and once that scan thinned here to its first point per
# 0.5 m voxel. SOLiD of robot3 must be robot4's of the thinned scan, number for number, and differ from robot4's of
# the full scan; the cached scan (point_count) stays the full one.
import math
import os
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import numpy as np
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from skid_msgs.msg import CommergeDescriptor, PoseReferenceStatus
from std_msgs.msg import Header

SHARED = {'num_height': 32, 'fov_up': 2.0, 'fov_down': -24.8, 'min_range': 3.0, 'max_range': 80.0, 'voxel_size': 0.4}
VOXEL = 0.5


def adapter(robot, extra):
    with open(os.path.join(get_package_share_directory('skid_keyframe'), 'config', 'solid_vlp16.yaml')) as f:
        params = yaml.safe_load(f)
    params.update(SHARED)
    params.update(robot_id=robot, descriptor='solid', accumulate_scans=1)
    params.update(extra)
    return launch_ros.actions.Node(package='skid_keyframe', executable='official_keyframe_adapter', namespace=robot,
                                   name='official_keyframe_adapter', output='screen', parameters=[params])


@pytest.mark.launch_test
def generate_test_description():
    launched = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('skid_keyframe'), 'launch', 'adapter.launch.py')),
        launch_arguments={'robot': 'robot2', 'descriptor': 'solid', 'lidar_type': 'avia',
                          'shared_solid': '1'}.items())
    refused = adapter('robot5', {'descriptor_voxel_m': -1.0})
    return launch.LaunchDescription([
        launched, adapter('robot3', {'descriptor_voxel_m': VOXEL}), adapter('robot4', {}), refused,
        launch_testing.actions.ReadyToTest()]), {'refused': refused}


def stamp(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def dense_scan():
    # 14 rings at -24..2 deg, 1440 azimuths: neighbours are a few centimetres apart, so most 0.5 m voxels hold several
    points = []
    for ring in range(14):
        el = math.radians(-24.0 + 2.0 * ring)
        for k in range(1440):
            az = math.radians(0.25 * k)
            r = 8.0 + 4.0 * math.sin(3.0 * az)
            points.append((r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el)))
    return np.asarray(points, dtype=np.float32)


def thinned(points, voxel):
    """The adapter's rule: the first point of every voxel, in the order of the scan."""
    seen, keep = set(), []
    for i, c in enumerate(np.floor(points.astype(np.float64) / voxel).astype(np.int64)):
        key = (int(c[0]), int(c[1]), int(c[2]))
        if key not in seen:
            seen.add(key)
            keep.append(i)
    return points[keep]


class TestSharedSolid(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_skid_keyframe_shared_solid')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def parameters(self, robot, names):
        client = self.node.create_client(GetParameters, f'/{robot}/official_keyframe_adapter/get_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=30.0), f'{robot}: no parameter service')
        future = client.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        self.assertTrue(future.done(), f'{robot}: no answer')
        out = {}
        for name, v in zip(names, future.result().values):
            out[name] = {2: v.integer_value, 3: v.double_value}.get(v.type)
        return out

    def test_launch_file_sets_the_shared_geometry(self, proc_output):
        got = self.parameters('robot2', ['num_height', 'fov_up', 'fov_down', 'min_range', 'max_range', 'voxel_size',
                                         'descriptor_voxel_m', 'accumulate_scans', 'effective_num_height'])
        for name, value in SHARED.items():
            self.assertEqual(got[name], value, name)
        self.assertEqual(got['descriptor_voxel_m'], VOXEL)
        self.assertEqual(got['effective_num_height'], 32)
        self.assertEqual(got['accumulate_scans'], 10)  # the Avia still gives 1 s of scans per keyframe
        proc_output.assertWaitFor('robot2 official SOLiD adapter ready; no GT input; elevation bins=32, FOV=-24.8:2, '
                                  'descriptor range=3:80, voxel=0.4', timeout=30)
        # without the launch argument the default is 0: no thinning
        self.assertEqual(self.parameters('robot4', ['descriptor_voxel_m'])['descriptor_voxel_m'], 0.0)

    def test_descriptor_is_of_the_thinned_scan(self):
        node = self.node
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        full = dense_scan()
        thin = thinned(full, VOXEL)
        self.assertLess(len(thin), len(full) // 2, 'the test scan must have several points per voxel')
        got = {'robot3': [], 'robot4': []}
        pubs = {}
        base_ns = node.get_clock().now().nanoseconds - 100_000_000_000  # every stamp is in the past
        for robot in got:
            node.create_subscription(CommergeDescriptor, f'/{robot}/commerge_transport/adapter/descriptors_out',
                                     got[robot].append, 100)
            status_pub = node.create_publisher(PoseReferenceStatus, f'/{robot}/pose_reference_status', latched)
            pubs[robot] = (node.create_publisher(PointCloud2, f'/{robot}/registered_scan', 5),
                           node.create_publisher(Odometry, f'/{robot}/state_estimation', 30), status_pub)
            status = PoseReferenceStatus()
            status.header.frame_id = f'{robot}/map'
            status.robot_id = robot
            status.pose_reference_mode = 'local_origin'
            status.local_map_frame = f'{robot}/map'
            status.origin_initialized = True
            status.origin_epoch = 1
            status.origin_source_stamp = stamp(base_ns - 1_000_000_000)
            status_pub.publish(status)
        self.spin(2.0)

        def send(robot, points, slot):
            header = Header(stamp=stamp(base_ns + slot * 2_000_000_000), frame_id=f'{robot}/map')
            odom = Odometry(header=header, child_frame_id=f'{robot}/velodyne')
            odom.pose.pose.orientation.w = 1.0
            before = len(got[robot])
            deadline = time.time() + 30.0
            while len(got[robot]) == before and time.time() < deadline:
                pubs[robot][0].publish(point_cloud2.create_cloud_xyz32(header, points))
                pubs[robot][1].publish(odom)
                self.spin(1.0)
            self.assertGreater(len(got[robot]), before, f'{robot}: no descriptor for slot {slot}')
            d = got[robot][-1]
            self.assertEqual((d.source_stamp.sec, d.source_stamp.nanosec), (header.stamp.sec, header.stamp.nanosec))
            return d

        with_voxel = send('robot3', full, 0)
        plain_full = send('robot4', full, 0)
        plain_thin = send('robot4', thin, 1)
        self.assertEqual(list(with_voxel.solid_range), list(plain_thin.solid_range))
        self.assertEqual(list(with_voxel.solid_angle), list(plain_thin.solid_angle))
        self.assertNotEqual(list(with_voxel.solid_range), list(plain_full.solid_range))
        # only the descriptor is of the thinned scan: the keyframe keeps every point
        self.assertEqual(with_voxel.point_count, len(full))
        self.assertEqual(plain_thin.point_count, len(thin))


class TestSharedSolidValues(unittest.TestCase):
    """shared_solid as roslaunch reads if="$(arg shared_solid)": true, 1, false, 0 in any case; no other word."""

    def test_values(self):
        import importlib.util
        path = os.path.join(get_package_share_directory('skid_keyframe'), 'launch', 'adapter.launch.py')
        spec = importlib.util.spec_from_file_location('adapter_launch', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        for value in ('true', 'True', 'TRUE', '1', ' 1 '):
            self.assertIs(mod.launch_bool('shared_solid', value), True, value)
        for value in ('false', 'False', '0'):
            self.assertIs(mod.launch_bool('shared_solid', value), False, value)
        for value in ('on', 'yes', '2', '', 'solid'):
            with self.assertRaisesRegex(RuntimeError, 'shared_solid must be true, false, 1 or 0'):
                mod.launch_bool('shared_solid', value)


@launch_testing.post_shutdown_test()
class TestSharedSolidShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output, refused):
        # the refusal itself: the node's own exit code and words, not any crash
        self.assertEqual(proc_info[refused].returncode, 1, 'descriptor_voxel_m -1 was not refused by the node')
        launch_testing.asserts.assertInStderr(proc_output, 'descriptor_voxel_m must be >= 0', refused)
        for info in proc_info:
            if info.action is not refused:
                self.assertIn(info.returncode, (0, -2, -15), info.process_name)
