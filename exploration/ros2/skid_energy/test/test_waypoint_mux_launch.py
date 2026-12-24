"""energy_waypoint_mux (ROS 2) on scripted inputs: the planner waypoint passes through, a wrong frame is refused,
an active energy return takes over (and is repeated at 10 Hz), the planner waypoint comes back when the return
ends, and a fleet commit closes the planner input, acknowledges once (latched) and opens the cooperative input.
"""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Header

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_energy', executable='energy_waypoint_mux', name='energy_waypoint_mux', namespace='robot1',
        output='screen', parameters=[{
            'pose_reference_mode': 'global_known', 'expected_navigation_frame': 'map',
            'cooperative_waypoint_topic': 'mtare/waypoint', 'cooperative_commit_topic': '/fleet/mtare/commit',
            'cooperative_ack_topic': 'mtare/waypoint_mux_switched'}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {}


class WaypointMuxTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_waypoint_mux')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def point(self, x, frame='map', stamp=None):
        m = PointStamped()
        m.header.frame_id = frame
        m.header.stamp = stamp or self.node.get_clock().now().to_msg()
        m.point.x = float(x)
        return m

    def test_selection(self):
        n = self.node
        out = []
        n.create_subscription(PointStamped, '/robot1/way_point_selected', lambda m: out.append(m.point.x), 50)
        tare = n.create_publisher(PointStamped, '/robot1/way_point_raw', 5)
        energy = n.create_publisher(PointStamped, '/robot1/energy_return_waypoint', 5)
        active = n.create_publisher(Bool, '/robot1/energy_return_active', 5)
        coop = n.create_publisher(PointStamped, '/robot1/mtare/waypoint', 5)
        commit = n.create_publisher(Header, '/fleet/mtare/commit', LATCHED)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and not all(
                p.get_subscription_count() for p in (tare, energy, active, coop, commit)):
            self.spin(0.1)
        self.spin(0.5)

        tare.publish(self.point(1))
        self.spin(0.3)
        self.assertEqual(out, [1.0])
        tare.publish(self.point(9, frame='odom'))  # wrong frame: refused
        self.spin(0.3)
        self.assertEqual(out, [1.0])
        tare.publish(self.point(2))
        self.spin(0.3)
        self.assertEqual(out, [1.0, 2.0])

        energy.publish(self.point(10))  # held until the return is active
        self.spin(0.3)
        self.assertEqual(out, [1.0, 2.0])
        active.publish(Bool(data=True))
        self.spin(0.5)
        self.assertEqual(out[2], 10.0)
        self.assertGreaterEqual(out.count(10.0), 4, out)  # repeated by the 10 Hz timer
        tare.publish(self.point(3))  # kept, not forwarded while returning
        self.spin(0.3)
        self.assertNotIn(3.0, out)
        self.spin(2.2)  # the energy waypoint (2 s timeout) is stale: no more repeats
        k = len(out)
        self.spin(0.5)
        self.assertEqual(len(out), k)
        active.publish(Bool(data=False))
        self.spin(0.3)
        self.assertEqual(out[-1], 3.0)

        acks = []
        n.create_subscription(Bool, '/robot1/mtare/waypoint_mux_switched', lambda m: acks.append(m.data), LATCHED)
        self.spin(0.5)
        self.assertEqual(acks, [False])  # latched at start
        h = Header(frame_id='fleet')
        h.stamp = n.get_clock().now().to_msg()
        commit.publish(h)
        self.spin(0.5)
        self.assertEqual(acks, [False, True])
        k = len(out)
        tare.publish(self.point(4))  # planner input closed after the commit
        self.spin(0.3)
        self.assertEqual(len(out), k)
        coop.publish(self.point(5))
        self.spin(0.3)
        self.assertEqual(out[k:], [5.0])
        coop.publish(self.point(6, stamp=h.stamp))  # not newer than the commit: refused
        self.spin(0.3)
        self.assertEqual(out[k:], [5.0])


@launch_testing.post_shutdown_test()
class WaypointMuxExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
