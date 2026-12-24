"""ROS 2 twin of the ROS 1 rostest stop_arbiter_node_integration: a lost battery safety stream fails closed.

Same node settings (existing and operator disabled, battery enabled with the core's default timeout and stale
policy, 50 Hz), wall time.
"""
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int8


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_energy', executable='stop_arbiter_node', name='stop_arbiter', namespace='arbiter_test',
        output='screen', parameters=[{
            'existing_stop_topic': 'existing_stop', 'battery_stop_topic': 'battery_stop',
            'operator_stop_topic': 'operator_stop', 'output_stop_topic': 'final_stop',
            'existing_enabled': False, 'battery_enabled': True, 'operator_enabled': False,
            # battery_timeout_s and battery_stale_policy left out: the core's source-specific defaults
            'publish_rate_hz': 50.0}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {}


class StopArbiterNodeIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_stop_arbiter_node_integration')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self._condition = threading.Condition()
        self._samples = []
        self._subscriber = self.node.create_subscription(
            Int8, '/arbiter_test/final_stop', self._on_stop,
            QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._publisher = self.node.create_publisher(
            Int8, '/arbiter_test/battery_stop', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_stop(self, message):
        self._samples.append((time.monotonic(), int(message.data)))

    def _wait_for_level_after(self, level, after, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if any(stamp >= after and value == level for stamp, value in self._samples):
                return True
        return False

    def test_default_battery_stale_policy_is_full_stop(self):
        deadline = time.monotonic() + 10.0
        while self._publisher.get_subscription_count() < 1:
            self.assertLess(time.monotonic(), deadline, 'battery input subscriber did not connect')
            rclpy.spin_once(self.node, timeout_sec=0.02)

        published_at = time.monotonic()
        self._publisher.publish(Int8(data=0))
        self.assertTrue(self._wait_for_level_after(0, published_at, 1.0), 'fresh battery stop=0 was not forwarded')
        self.assertTrue(self._wait_for_level_after(2, published_at + 0.9, 2.0),
                        'stale battery stream did not fail closed with stop=2')


@launch_testing.post_shutdown_test()
class StopArbiterExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
