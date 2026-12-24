"""speed_arbiter_node and tare_exploration_input_gate (ROS 2) on scripted inputs: the speed passes through
unchanged by default and is limited by a fresh battery limit when enabled; registered scans pass until the energy
mission suspends exploration and pass again on resume.
"""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='skid_energy', executable='speed_arbiter_node', name='speed_arbiter',
                                namespace='plain', output='screen'),
        launch_ros.actions.Node(package='skid_energy', executable='speed_arbiter_node', name='speed_arbiter',
                                namespace='limited', output='screen',
                                parameters=[{'enable_battery_limit': True, 'limit_timeout_s': 1.0}]),
        launch_ros.actions.Node(package='skid_energy', executable='tare_exploration_input_gate',
                                name='tare_exploration_input_gate', namespace='robot1', output='screen'),
        launch_testing.actions.ReadyToTest()]), {}


class SpeedGateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_speed_gate')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_connected(self, pubs):
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not all(p.get_subscription_count() for p in pubs):
            self.spin(0.1)
        self.spin(0.3)

    def test_speed(self):
        n = self.node
        got = {'plain': [], 'limited': []}
        pubs = {}
        for ns in got:
            n.create_subscription(Float32, '/%s/final_speed' % ns, lambda m, ns=ns: got[ns].append(m.data), 10)
            pubs[ns] = (n.create_publisher(Float32, '/%s/speed' % ns, 5),
                        n.create_publisher(Float32, '/%s/battery_speed_limit' % ns, 5))
        self.wait_connected([p for pair in pubs.values() for p in pair])
        for ns in got:
            pubs[ns][1].publish(Float32(data=0.5))
        self.spin(0.2)
        for ns in got:
            pubs[ns][0].publish(Float32(data=-1.5))
            pubs[ns][0].publish(Float32(data=float('nan')))  # dropped
        self.spin(0.3)
        self.assertEqual(got['plain'], [-1.5])
        self.assertEqual(got['limited'], [-0.5])  # sign kept, magnitude limited
        self.spin(1.2)  # the limit is stale: forwarded unchanged
        pubs['limited'][0].publish(Float32(data=1.2))
        self.spin(0.3)
        self.assertAlmostEqual(got['limited'][-1], 1.2, places=6)

    def test_scan_gate(self):
        n = self.node
        out = []
        n.create_subscription(PointCloud2, '/robot1/registered_scan_tare', lambda m: out.append(m.width), 10)
        scan = n.create_publisher(PointCloud2, '/robot1/registered_scan', 2)
        suspend = n.create_publisher(Bool, '/robot1/energy_exploration_suspended', 2)
        self.wait_connected([scan, suspend])

        def send(w):
            m = PointCloud2()
            m.width = w
            scan.publish(m)
            self.spin(0.2)

        send(1)
        suspend.publish(Bool(data=True))
        self.spin(0.2)
        send(2)
        suspend.publish(Bool(data=False))
        self.spin(0.2)
        send(3)
        self.assertEqual(out, [1, 3])


@launch_testing.post_shutdown_test()
class SpeedGateExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
