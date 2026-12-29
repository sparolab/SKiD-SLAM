"""teammate_crop.py and map_dump.py (ROS 2) on scripted inputs, wall time.

teammate_crop (robot1, a Scout, with the ANYmal robot2): a cloud and its transform of the same stamp come back
without the points inside robot2's body (pose from gbplanner/coop/mate), with the rest unchanged; a cloud without
a teammate pose passes whole. A second instance as SKID_MASK_TEAMMATES_HEIGHT starts it in ROS 1 (whole_body,
transform_tolerance_s 0.15, log_name teammate_crop_height) also cuts the points under the body, takes a transform
0.1 s older than the cloud, which the first instance does not, and writes its own log. map_dump (robot2): the falling edge of rf_arrival_hold opens map_dump_robot2.bin with
its header, scans within radius_m of the sensor are written with the last odometry pose,
and the file is closed when the window (here 3 s) ends.
"""
import json
import os
import struct
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import numpy as np
import pytest
import rclpy
import rclpy.duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_crop_dump_test_')


@pytest.mark.launch_test
def generate_test_description():
    crop = launch_ros.actions.Node(
        package='skid_coop', executable='teammate_crop.py', name='teammate_crop', namespace='robot1',
        output='screen', additional_env={'SKID_R2_PLATFORM': 'anymal_c'},
        parameters=[{'robot': 'robot1', 'platform': 'scout', 'mates': 'robot2', 'log_dir': LOG_DIR}])
    height = launch_ros.actions.Node(
        package='skid_coop', executable='teammate_crop.py', name='teammate_crop_height', namespace='robot1',
        output='screen', additional_env={'SKID_R2_PLATFORM': 'anymal_c'},
        parameters=[{'robot': 'robot1', 'platform': 'scout', 'mates': 'robot2', 'log_dir': LOG_DIR,
                     'log_name': 'teammate_crop_height', 'whole_body': True, 'transform_tolerance_s': 0.15}])
    dump = launch_ros.actions.Node(
        package='skid_coop', executable='map_dump.py', name='map_dump', namespace='robot2', output='screen',
        parameters=[{'robot': 'robot2', 'log_dir': LOG_DIR, 'window_s': 3.0, 'radius_m': 5.0}])
    return launch.LaunchDescription([crop, height, dump, launch_testing.actions.ReadyToTest()]), {}


def cloud(points, stamp, frame='robot1/os_sensor'):
    pts = np.asarray(points, np.float32)
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, c in enumerate(['x', 'y', 'z'])]
    m.point_step, m.row_step, m.is_dense = 12, 12 * len(pts), True
    m.data = pts.tobytes()
    return m


def xyz(msg):
    return np.frombuffer(bytes(msg.data), np.float32).reshape(-1, 3)


class CropDumpTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_crop_dump')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def connect(self, pubs):
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and not all(p.get_subscription_count() for p in pubs):
            self.spin(0.1)
        self.spin(0.3)

    def test_teammate_crop(self):
        n = self.node
        out = []
        n.create_subscription(PointCloud2, '/robot1/teammate_crop/cloud_out', out.append, 4)
        cin = n.create_publisher(PointCloud2, '/robot1/teammate_crop/cloud_in', 4)
        tf = n.create_publisher(TransformStamped, '/robot1/teammate_crop/transform', 50)
        mate = n.create_publisher(Odometry, '/robot1/gbplanner/coop/mate', 20)
        self.connect([cin, tf, mate])
        rng = np.random.default_rng(0)
        body = np.c_[rng.uniform(4.6, 5.4, 50), rng.uniform(-0.3, 0.3, 50), rng.uniform(0.3, 0.9, 50)]
        wall = np.c_[np.full(30, 8.0), rng.uniform(-2, 2, 30), rng.uniform(0, 2, 30)]
        pts = np.vstack([body, wall])

        def send(with_mate):
            stamp = n.get_clock().now().to_msg()
            if with_mate:
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'robot1/map', 'robot2/map'
                o.pose.pose.position.x, o.pose.pose.position.z = 5.0, 0.88
                mate.publish(o)
                self.spin(0.2)
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'robot1/map', 'robot1/os_sensor'
            t.transform.rotation.w = 1.0
            tf.publish(t)
            cin.publish(cloud(pts, stamp))
            self.spin(0.5)

        send(False)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0].width, len(pts))  # no teammate pose: whole
        send(True)
        self.assertEqual(len(out), 2)
        got = xyz(out[1])
        self.assertEqual(len(got), len(wall))  # the body is cut, the wall kept
        self.assertTrue(np.allclose(got, wall.astype(np.float32)))
        self.assertEqual(out[1].header.frame_id, 'robot1/os_sensor')

    def test_teammate_crop_whole_body(self):  # after test_teammate_crop (by name)
        from skid_coop import teammate_crop as T  # the ROS 1 package's module, installed with this package
        n = self.node
        out = {'teammate_crop': [], 'teammate_crop_height': []}
        pubs = {}
        for name in out:
            n.create_subscription(PointCloud2, '/robot1/%s/cloud_out' % name, out[name].append, 4)
            pubs[name] = (n.create_publisher(PointCloud2, '/robot1/%s/cloud_in' % name, 4),
                          n.create_publisher(TransformStamped, '/robot1/%s/transform' % name, 50))
        mate = n.create_publisher(Odometry, '/robot1/gbplanner/coop/mate', 20)
        self.connect([p for pair in pubs.values() for p in pair] + [mate])
        centre = (5.0, 0.0, 0.88)
        body_low = T.volume('anymal_c', centre, 0.0, 0.0)[3]
        whole_low = T.volume('anymal_c', centre, 0.0, 0.0, True)[3]
        self.assertLess(whole_low + 0.1, body_low - 0.05)
        rng = np.random.default_rng(1)
        body = np.c_[rng.uniform(4.6, 5.4, 50), rng.uniform(-0.3, 0.3, 50), rng.uniform(0.3, 0.9, 50)]
        under = np.c_[rng.uniform(4.6, 5.4, 20), rng.uniform(-0.3, 0.3, 20),
                      rng.uniform(whole_low + 0.05, body_low - 0.03, 20)]  # feet and the floor under the teammate
        wall = np.c_[np.full(30, 8.0), rng.uniform(-2, 2, 30), rng.uniform(0, 2, 30)]
        pts = np.vstack([body, under, wall])

        def send(transform_older_s):
            now = n.get_clock().now()
            stamp = now.to_msg()
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'robot1/map', 'robot2/map'
            o.pose.pose.position.x, o.pose.pose.position.z = centre[0], centre[2]
            mate.publish(o)
            self.spin(0.2)
            t = TransformStamped()
            t.header.stamp = (now - rclpy.duration.Duration(seconds=transform_older_s)).to_msg()
            t.header.frame_id, t.child_frame_id = 'robot1/map', 'robot1/os_sensor'
            t.transform.rotation.w = 1.0
            for cin, tf in pubs.values():
                tf.publish(t)
                cin.publish(cloud(pts, stamp))
            self.spin(0.5)

        send(0.0)  # the same stamp: both match; only the second instance cuts under the body
        self.assertEqual((len(out['teammate_crop']), len(out['teammate_crop_height'])), (1, 1))
        self.assertTrue(np.allclose(xyz(out['teammate_crop'][0]), np.vstack([under, wall]).astype(np.float32)))
        self.assertTrue(np.allclose(xyz(out['teammate_crop_height'][0]), wall.astype(np.float32)))

        send(0.1)  # the transform is 0.1 s older than the cloud: inside 0.15 s, outside the default 0.001 s
        self.assertEqual(len(out['teammate_crop_height']), 2)
        self.assertTrue(np.allclose(xyz(out['teammate_crop_height'][1]), wall.astype(np.float32)))
        self.assertEqual(len(out['teammate_crop']), 1)  # the first instance still waits for its transform
        self.spin(0.3)
        late = TransformStamped()  # more than 0.5 s after the cloud: the first instance gives up and passes it whole
        late.header.stamp = n.get_clock().now().to_msg()
        late.header.frame_id, late.child_frame_id = 'robot1/map', 'robot1/os_sensor'
        late.transform.rotation.w = 1.0
        pubs['teammate_crop'][1].publish(late)
        self.spin(0.5)
        self.assertEqual(len(out['teammate_crop']), 2)
        self.assertEqual(out['teammate_crop'][1].width, len(pts))

        for name in out:  # each instance has its own log
            path = os.path.join(LOG_DIR, '%s_robot1.jsonl' % name)
            self.assertTrue(os.path.isfile(path), path)
            with open(path) as f:
                self.assertEqual(json.loads(f.readline())['event'], 'start')

    def test_map_dump(self):
        n = self.node
        hold = n.create_publisher(Bool, '/robot2/rf_arrival_hold',  # latched, as the inlet's
                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        odom = n.create_publisher(Odometry, '/robot2/gbplanner/odometry', 5)
        self.connect([hold, odom])
        o = Odometry()
        o.header.frame_id = 'robot2/map'
        o.pose.pose.position.x, o.pose.pose.orientation.w = 3.0, 1.0
        odom.publish(o)
        hold.publish(Bool(data=False))
        hold.publish(Bool(data=True))
        self.spin(0.3)
        hold.publish(Bool(data=False))  # the release
        self.spin(0.5)
        path = os.path.join(LOG_DIR, 'map_dump_robot2.bin')
        self.assertTrue(os.path.isfile(path))
        scan = n.create_publisher(PointCloud2, '/robot2/sensor_scan', 2)
        self.connect([scan])
        scan.publish(cloud([[1, 0, 0], [0, 2, 0], [9, 0, 0]], n.get_clock().now().to_msg(), 'robot2/sensor'))
        self.spin(3.5)  # the 3 s window ends: the node closes the file (it is written unflushed, as in ROS 1)
        with open(path, 'rb') as f:
            data = f.read()
        self.assertEqual(data[:4], b'MDP1')
        (hl,) = struct.unpack('<I', data[4:8])
        head = json.loads(data[8:8 + hl])
        self.assertEqual((head['robot'], head['release_cause']), ('robot2', 'hold'))
        rec = data[8 + hl:]
        vals = struct.unpack('<d7dI', rec[:68])
        self.assertEqual(vals[1], 3.0)   # the pose x
        self.assertEqual(vals[8], 2)     # the 9 m point is outside radius_m


@launch_testing.post_shutdown_test()
class CropDumpExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
