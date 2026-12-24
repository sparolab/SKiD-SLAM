"""Actual ROS 2 node/worker with synthetic Campus-configured model poses (twin of distance_only_observation.test)."""
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest

import pytest
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter
import launch_testing.actions
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from skid_rf_sim.msg import SionnaLinkObservation, SionnaObservationStatus

SHARE = get_package_share_directory('skid_rf_sim')
CONFIG = os.path.join(SHARE, 'config', 'campus_fixed_anchor_three.yaml')
LOG_DIR = tempfile.mkdtemp(prefix='skid_distance_only_ros_test_')
MODEL_POSES_TOPIC = '/skid/model_poses'


@pytest.mark.launch_test
def generate_test_description():
    # RF observations must work even when no RT geometry/environment exists.
    with open(CONFIG, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    config.update(scene_path='/missing/distance_test_wall.xml',
                  scene_metadata_path='/missing/distance_test_wall.json',
                  worker_python='/missing/sionna/python')
    test_config = os.path.join(LOG_DIR, 'campus_missing_rf_assets.yaml')
    with open(test_config, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(config, stream)
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'observation.launch.py')),
            launch_arguments={
                'config': test_config, 'scenario': 'campus',
                'propagation_model': 'distance_only', 'log_dir': LOG_DIR,
                'model_poses_topic': MODEL_POSES_TOPIC,
                'model_poses_type': 'tf2_msgs/msg/TFMessage',
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def wait_until(predicate, timeout, what):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.05)
    raise AssertionError('timed out waiting for ' + what)


class DistanceOnlyObservationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('distance_only_observation_test')
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spin_thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin_thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.try_shutdown()

    def setUp(self):
        self.lock = threading.Lock()
        self.links = {}
        self.status = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock = self.node.create_publisher(Clock, '/clock', latched)
        self.models = self.node.create_publisher(TFMessage, MODEL_POSES_TOPIC, 1)
        self.link_sub = self.node.create_subscription(
            SionnaLinkObservation, '/sionna_observation/links', self.on_link, 200)
        self.status_sub = self.node.create_subscription(
            SionnaObservationStatus, '/sionna_observation/status', self.on_status,
            QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        with open(CONFIG, encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        self.radios = config['radios']
        self.anchor = self.radios['anchor_1']['fixed_position']
        self.frequency = config['frequency_hz']
        # DDS discovery: the node subscribes to poses only after its worker is ready.
        wait_until(lambda: self.clock.get_subscription_count() > 0
                   and self.models.get_subscription_count() > 0
                   and self.node.count_publishers('/sionna_observation/links') > 0,
                   30., 'the observation node to match the test topics')

    def tearDown(self):
        for entity in (self.link_sub, self.status_sub):
            self.node.destroy_subscription(entity)
        for entity in (self.clock, self.models):
            self.node.destroy_publisher(entity)

    def on_link(self, message):
        with self.lock:
            self.links.setdefault((message.source_stamp.sec, message.source_stamp.nanosec), {})[
                (message.tx_id, message.rx_id)] = message

    def on_status(self, message):
        with self.lock:
            self.status = message

    def observe(self, stamp, robot1_offset, turn=False):
        a = self.anchor
        positions = {'anchor_1': a,
                     'robot1': [a[0] + robot1_offset, a[1], a[2]],
                     'robot2': [a[0], a[1] + 10., a[2]],
                     'robot3': [a[0], a[1], a[2] + 5.]}
        poses = TFMessage()
        for name, antenna in positions.items():
            transform = TransformStamped()
            transform.header.frame_id = 'world'
            transform.child_frame_id = name
            t = transform.transform.translation
            t.x, t.y, t.z = (float(value) for value in antenna)
            if name != 'anchor_1':
                self.assertEqual(self.radios[name]['base_to_antenna_xyz'][:2], [0., 0.])
                t.z -= self.radios[name]['base_to_antenna_xyz'][2]
            transform.transform.rotation.w = 1.
            if name == 'robot1' and turn:
                transform.transform.rotation.w, transform.transform.rotation.z = 0., 1.
            poses.transforms.append(transform)
        # Non-radio world objects must not enter the RF computation.
        wall = TransformStamped()
        wall.header.frame_id = 'world'
        wall.child_frame_id = 'synthetic_nonradio_wall'
        wall.transform.translation.x = float(a[0] + robot1_offset / 2.)
        wall.transform.translation.y = float(a[1])
        wall.transform.translation.z = float(a[2])
        wall.transform.rotation.w = 1.
        poses.transforms.append(wall)
        clock = Clock()
        clock.clock.sec = int(stamp)
        key = (int(stamp), 0)
        deadline = time.monotonic() + 15.
        while time.monotonic() < deadline:
            self.clock.publish(clock)
            time.sleep(.03)
            self.models.publish(poses)
            time.sleep(.04)
            with self.lock:
                result = dict(self.links.get(key, {}))
            if len(result) == 12:
                for (tx, rx), message in result.items():
                    self.assertEqual(message.status, 'VALID')
                    self.assertEqual(message.backend, 'distance_only')
                    self.assertEqual(message.scene_id, 'campus_distance_only')
                    self.assertTrue(message.config_id.endswith(':distance_only_fspl_v1'))
                    self.assertEqual(message.path_count, 1)
                    self.assertEqual(message.sionna_version, '')
                    distance = math.sqrt(sum((p - q) ** 2 for p, q in zip(positions[tx], positions[rx])))
                    expected = self.radios[tx]['tx_power_dbm'] - 20. * math.log10(
                        4. * math.pi * self.frequency * max(distance, 1.) / 299792458.)
                    self.assertAlmostEqual(message.simulated_rx_power_dbm, expected, places=8)
                    self.assertEqual(message.tx_source_type, 'fixed_anchor' if tx == 'anchor_1' else 'moving_peer')
                return result
        self.fail('No complete distance-only observation: %r' % self.status)

    def test_campus_links_use_3d_distance_without_rf_assets(self):
        first = self.observe(1., 5.)
        opposite = self.observe(2., -5., turn=True)
        farther = self.observe(3., 10.)
        key = ('anchor_1', 'robot1')
        power = first[key].simulated_rx_power_dbm
        self.assertEqual(power, first[('anchor_1', 'robot3')].simulated_rx_power_dbm)
        self.assertEqual(power, opposite[key].simulated_rx_power_dbm)
        drop = power - farther[key].simulated_rx_power_dbm
        self.assertAlmostEqual(drop, 6.020599913279624, places=8)
        result = dict(status='PASS', fixture='synthetic TFMessage poses; real ROS 2 node/worker; no simulator',
                      scene='campus', backend='distance_only', links_per_snapshot=12, snapshots=3,
                      rf_scene_files='deliberately missing', power_5m_dbm=power,
                      power_10m_dbm=farther[key].simulated_rx_power_dbm,
                      distance_doubling_drop_db=drop, altitude_included=True,
                      equal_radius_orientation_invariant=True)
        output = Path(LOG_DIR) / 'contract.json'
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + '\n')
