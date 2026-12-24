"""A burst of N messages on an outbox topic the relay has not seen before must all reach the teammate, in order.

ROS 2 twin of the ROS 1 rostest test/relay_burst.test + test_burst.py (new_topic_hold_s).
"""
import os
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

N = 60
LINK_LOG = os.path.join(tempfile.mkdtemp(prefix='skid_link_relay_burst_'), 'link_log.csv')


@pytest.mark.launch_test
def generate_test_description():
    relay = launch_ros.actions.Node(
        package='skid_link_relay', executable='skid_link_relay_node', name='skid_link_relay', output='screen',
        parameters=[{'robots': ['r1', 'r2', 'r3'], 'link_log': LINK_LOG}])
    return launch.LaunchDescription([relay, launch_testing.actions.ReadyToTest()]), {'relay': relay}


class BurstTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_relay_burst')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout):
        end = time.time() + timeout
        while time.time() < end and not predicate():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_burst_on_a_new_topic(self):
        got = []
        # Volatile on purpose: no history from transient_local, so only the relay's hold can keep the burst.
        qos = QoSProfile(depth=2 * N, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        sub = self.node.create_subscription(String, '/r1/skid/link/r3/scan_req_to_r1', lambda m: got.append(m.data),
                                            qos)
        pub = self.node.create_publisher(String, '/r3/skid/out/scan_req_to_r1', 2 * N)
        self.spin_until(lambda: pub.get_subscription_count() > 0, 20)
        self.assertGreater(pub.get_subscription_count(), 0, 'relay does not subscribe the outbox')
        for i in range(N):  # back to back, as merge nodes send one check's requests
            pub.publish(String(data=str(i)))
        self.spin_until(lambda: len(got) >= N, 10)
        self.spin_until(lambda: False, 0.5)
        self.assertEqual(got, [str(i) for i in range(N)])
        self.node.destroy_subscription(sub)


@launch_testing.post_shutdown_test()
class BurstExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
