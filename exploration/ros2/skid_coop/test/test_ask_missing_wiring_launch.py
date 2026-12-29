"""SKID_COOP_ASK_MISSING=on through both launch files of a robot: coop_node.launch.py and coop_view.launch.py.

With the variable on, ROS 1 does two things for a robot: skid_robot.launch moves coop_node's terrain from
skid/out/coop_terrain to coop/terrain_out, and coop_view.launch gives coop_view ask_missing, which makes it read
coop/terrain_out and number the terrain for the link. One half without the other loses the robot's terrain without a
message. Here both nodes of robot1 are started by their ROS 2 launch files with the variable on, and the test looks at
the graph of the running nodes:

  - coop_node publishes /robot1/coop/terrain_out and nobody publishes /robot1/skid/out/coop_terrain;
  - coop_view reads /robot1/coop/terrain_out, has ask_missing true and publishes the numbered announcements
    (skid/out/coop_parts).
What the nodes then do with the messages is in test_ask_missing_launch.py (coop_view, the relay) and in the ROS-free
tests of coop_parts.py.
"""
import os
import tempfile
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rcl_interfaces.srv import GetParameters

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_ask_missing_wiring_')
ROBOT, MATE = 'robot1', 'robot9'
OUT, OLD, PARTS = '/%s/coop/terrain_out' % ROBOT, '/%s/skid/out/coop_terrain' % ROBOT, '/%s/skid/out/coop_parts' % ROBOT


@pytest.mark.launch_test
def generate_test_description():
    os.environ['SKID_COOP_ASK_MISSING'] = 'on'  # read by both launch files, as in a run
    share = os.path.join(get_package_share_directory('skid_coop'), 'launch')
    node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'coop_node.launch.py')),
        launch_arguments={'robot': ROBOT, 'index': '1', 'platform': 'scout', 'mates': MATE, 'log_dir': LOG_DIR,
                          'start': 'true', 'use_sim_time': 'false'}.items())
    view = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'coop_view.launch.py')),
        launch_arguments={'robot': ROBOT, 'mates': MATE, 'log_dir': LOG_DIR, 'use_sim_time': 'false'}.items())
    return launch.LaunchDescription([node, view, launch_testing.actions.ReadyToTest()]), {}


class AskMissingWiringTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_ask_missing_wiring')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def names(self, infos):
        return sorted('%s/%s' % (i.node_namespace.rstrip('/'), i.node_name) for i in infos)

    def graph(self):
        n = self.node
        return (self.names(n.get_publishers_info_by_topic(OUT)), self.names(n.get_subscriptions_info_by_topic(OUT)),
                self.names(n.get_publishers_info_by_topic(OLD)), self.names(n.get_publishers_info_by_topic(PARTS)))

    def test_terrain_goes_from_coop_node_to_coop_view(self):
        node, view = '/%s/coop_node' % ROBOT, '/%s/coop_view' % ROBOT
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            running = set(('%s/%s' % (ns.rstrip('/'), name)) for name, ns in self.node.get_node_names_and_namespaces())
            pub_out, sub_out, pub_old, pub_parts = self.graph()
            if {node, view} <= running and pub_out and sub_out and pub_parts:
                break
        else:
            self.fail('not in the graph after 60 s: nodes %s, %s publishers %s, subscriptions %s, %s publishers %s'
                      % (sorted(running), OUT, pub_out, sub_out, PARTS, pub_parts))
        time.sleep(1.0)  # a publisher on the old name would be there by now: both come from the node's constructor
        pub_out, sub_out, pub_old, pub_parts = self.graph()
        self.assertEqual(pub_out, [node], 'coop_node.launch.py must send the terrain to %s' % OUT)
        self.assertEqual(pub_old, [], 'with the variable on nobody publishes %s' % OLD)
        self.assertEqual(sub_out, [view], 'coop_view.launch.py must give coop_view ask_missing: it reads %s' % OUT)
        self.assertEqual(pub_parts, [view])

    def test_coop_view_has_the_parameter(self):
        client = self.node.create_client(GetParameters, '/%s/coop_view/get_parameters' % ROBOT)
        self.assertTrue(client.wait_for_service(timeout_sec=60.0))
        future = client.call_async(GetParameters.Request(names=['ask_missing']))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=20.0)
        self.assertTrue(future.done())
        self.assertEqual([v.bool_value for v in future.result().values], [True])


@launch_testing.post_shutdown_test()
class AskMissingWiringExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
