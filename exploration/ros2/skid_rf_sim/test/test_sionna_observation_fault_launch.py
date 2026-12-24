"""Pause, reset and worker failure of the real ROS 2 node (twin of sionna_observation_fault.test)."""
import os
import signal
import tempfile
import threading
import time
import unittest

import pytest
import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from skid_rf_sim.msg import SionnaLinkObservation, SionnaObservationStatus

MODEL_POSES_TOPIC = '/skid/model_poses'


@pytest.mark.launch_test
def generate_test_description():
    with open(os.path.join(get_package_share_directory('skid_rf_sim'), 'config', 'garage.yaml'),
              encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    config.update(
        use_sim_time=True, scenario='garage', propagation_model='distance_only',
        worker_script=os.path.join(get_package_prefix('skid_rf_sim'), 'lib', 'skid_rf_sim',
                                   'sionna_rt_worker.py'),
        update_hz=2.0, model_poses_topic=MODEL_POSES_TOPIC)
    config['logging']['directory'] = tempfile.mkdtemp(prefix='skid_rf_sionna_fault_test_')
    params = os.path.join(config['logging']['directory'], 'params.yaml')
    with open(params, 'w', encoding='utf-8') as stream:
        yaml.safe_dump({'/**': {'ros__parameters': config}}, stream)
    return LaunchDescription([
        Node(package='skid_rf_sim', executable='sionna_observation_node.py',
             name='sionna_observation', output='screen', parameters=[params]),
        launch_testing.actions.ReadyToTest(),
    ])


class SionnaObservationFaultTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('sionna_observation_fault_test')
        cls.lock = threading.Lock()
        cls.links = []
        cls.statuses = []
        latched = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.clock_pub = cls.node.create_publisher(Clock, '/clock', latched)
        cls.models_pub = cls.node.create_publisher(TFMessage, MODEL_POSES_TOPIC, 2)
        cls.link_sub = cls.node.create_subscription(
            SionnaLinkObservation, '/sionna_observation/links', cls._link, 200)
        cls.status_sub = cls.node.create_subscription(
            SionnaObservationStatus, '/sionna_observation/status', cls._status,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spin_thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin_thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.try_shutdown()

    @classmethod
    def _link(cls, message):
        with cls.lock:
            cls.links.append(message)

    @classmethod
    def _status(cls, message):
        with cls.lock:
            cls.statuses.append(message)

    @classmethod
    def wait_for(cls, predicate, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with cls.lock:
                if predicate():
                    return
            time.sleep(0.05)
        raise AssertionError('timed out waiting for condition')

    @staticmethod
    def model_poses(x_offset=0.0):
        message = TFMessage()
        for name, (x, y, z) in zip(('robot1', 'robot2', 'robot3'),
                                   ((9.0 + x_offset, 17.0, 0.5),
                                    (11.0, 17.0, 0.5), (9.0, 19.0, 0.5))):
            transform = TransformStamped()
            transform.header.frame_id = 'world'
            transform.child_frame_id = name
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
            transform.transform.rotation.w = 1.0
            message.transforms.append(transform)
        return message

    @staticmethod
    def clock(seconds):
        message = Clock()
        message.clock.sec = int(seconds)
        message.clock.nanosec = int(round((seconds - int(seconds)) * 1e9))
        return message

    @classmethod
    def publish_at(cls, seconds, x_offset=0.0, repeats=5):
        clock = cls.clock(seconds)
        models = cls.model_poses(x_offset)
        for _ in range(repeats):
            cls.clock_pub.publish(clock)
            cls.models_pub.publish(models)
            time.sleep(0.05)

    @classmethod
    def publish_clock_only(cls, seconds, repeats=5):
        clock = cls.clock(seconds)
        for _ in range(repeats):
            cls.clock_pub.publish(clock)
            time.sleep(0.05)

    def node_names(self):
        return [name for name, _ in self.node.get_node_names_and_namespaces()]

    def test_pause_reset_and_worker_failure_are_explicit(self):
        # The bridge intentionally creates its pose subscription only after
        # the isolated worker is ready. Seed /clock, wait for that boundary
        # and for DDS matching, and only then publish the first physical snapshot.
        self.wait_for(lambda: self.clock_pub.get_subscription_count() > 0, 30.0)
        self.publish_clock_only(1.0)
        self.wait_for(lambda: self.statuses and self.statuses[-1].worker_ready, 30.0)
        self.wait_for(lambda: self.models_pub.get_subscription_count() > 0
                      and self.node.count_publishers('/sionna_observation/links') > 0)
        self.publish_clock_only(1.0)
        self.publish_at(1.0)
        self.wait_for(lambda: len(self.links) >= 12)
        self.wait_for(lambda: self.statuses and
                      self.statuses[-1].results_received >= 1)
        with self.lock:
            first_status = self.statuses[-1]
            first_created = int(first_status.snapshots_created)
            first_run = int(first_status.run_id)
            first_result_count = int(first_status.results_received)
        self.assertEqual(first_run, 1)
        self.assertGreaterEqual(first_result_count, 1)

        # A paused simulator may continue publishing poses. Equal source
        # stamps must not create fresh physical snapshots.
        self.publish_at(1.0, repeats=12)
        time.sleep(0.8)
        with self.lock:
            paused_status = self.statuses[-1]
        self.assertEqual(int(paused_status.snapshots_created), first_created)
        self.assertGreater(int(paused_status.repeated_sim_stamp_count), 0)

        self.publish_at(2.0, x_offset=0.5)
        self.wait_for(lambda: self.statuses[-1].results_received >
                      first_result_count)
        with self.lock:
            advanced_snapshot = int(self.statuses[-1].latest_snapshot_id)

        # Backward /clock creates a new run epoch. Results from the old epoch
        # cannot be relabeled as observations from the new simulation run.
        self.publish_at(0.1, x_offset=1.0)
        self.wait_for(lambda: self.statuses[-1].run_id == 2 and
                      self.statuses[-1].latest_snapshot_id > advanced_snapshot)
        with self.lock:
            reset_status = self.statuses[-1]
            run_two_links = [item for item in self.links if item.run_id == 2]
        self.assertEqual(int(reset_status.reset_count), 1)
        self.assertTrue(run_two_links)
        self.assertTrue(all((item.source_stamp.sec, item.source_stamp.nanosec) == (0, 100000000)
                            for item in run_two_links))

        # Terminate only the worker created by this test. The ROS bridge must
        # stay alive and make the wireless layer explicitly unavailable.
        worker_pid = int(reset_status.worker_pid)
        self.assertGreater(worker_pid, 1)
        os.kill(worker_pid, signal.SIGTERM)
        self.wait_for(lambda: self.statuses and
                      not self.statuses[-1].worker_alive and
                      self.statuses[-1].last_status == 'WORKER_EXITED')
        self.assertIn('sionna_observation', self.node_names())
        with self.lock:
            results_before = int(self.statuses[-1].results_received)
        self.publish_at(1.0, x_offset=1.5)
        time.sleep(1.0)
        with self.lock:
            final_status = self.statuses[-1]
        self.assertFalse(final_status.worker_alive)
        self.assertFalse(final_status.worker_ready)
        self.assertEqual(int(final_status.results_received), results_before)
