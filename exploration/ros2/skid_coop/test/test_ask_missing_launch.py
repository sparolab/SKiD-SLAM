"""SKID_COOP_ASK_MISSING in ROS 2: coop_view's numbered announcements through the link relay, wall time.

Started: coop_view of robot1 through coop_view.launch.py, teammate robot9, and the link relay through its launch file,
both with SKID_COOP_ASK_MISSING=on, for robot1 and robot9. robot9 is this test: the ROS 1 package's skid_coop.coop_parts.Parts,
the same class the node uses, speaking on robot9's outbox and listening on robot9's delivered topics. So every message
goes through the relay's routes coop_parts, coop_ask_to_<b> and coop_piece_to_<b>.

  - robot1's own map and terrain go out numbered on skid/out/coop_parts and reach robot9 whole; nothing publishes
    skid/out/coop_known.
  - robot9 makes three map announcements and loses the second (it is never put on the link). robot1 asks for it on
    coop_ask_to_robot9, robot9 answers with a piece on coop_piece_to_robot1, and after the join the planner of robot1
    gets every cell of the three on gbplanner/coop/team_known. The log has `asks` and `gaps_closed`.
  - robot9's terrain comes out of robot1's coop_view on skid/link/robot9/coop_terrain, where coop_node reads it.
  - coop_node.launch.py moves coop_node's skid/out/coop_terrain to coop/terrain_out only with the variable on.
The rules themselves (what is asked, when, in which pieces) are tested without ROS by the ROS 1 package's
test_coop_parts.py, which this package runs in place.
"""
import array
import importlib.util
import json
import os
import sys
import tempfile
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Transform
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState
from std_msgs.msg import UInt8MultiArray

from skid_coop import coop_parts as P

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'common',
                                                'skid_coop', 'test')))
from linksim import cells, terrain  # noqa: E402  (the ROS 1 tests' makers of map cells and terrain bytes)

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_ask_missing_test_')
ME, NODE = 'robot9', 'robot1'


@pytest.mark.launch_test
def generate_test_description():
    os.environ['SKID_COOP_ASK_MISSING'] = 'on'  # read by the relay's launch file, as in a run
    relay = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('skid_link_relay'), 'launch', 'skid_link_relay.launch.py')),
        launch_arguments={'robots': '[%s, %s]' % (NODE, ME), 'link_log': os.path.join(LOG_DIR, 'link_log.csv'),
                          'link_mode': 'ideal', 'use_sim_time': 'false'}.items())
    # no ask_missing here: coop_view.launch.py sets it from the variable, as the ROS 1 launch file does
    view = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('skid_coop'), 'launch', 'coop_view.launch.py')),
        launch_arguments={'robot': NODE, 'mates': ME, 'log_dir': LOG_DIR, 'use_sim_time': 'false'}.items())
    return launch.LaunchDescription([relay, view, launch_testing.actions.ReadyToTest()]), {}


def bytes_msg(data):
    return UInt8MultiArray(data=array.array('B', bytes(data)))


def cloud(points, frame, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(points)
    m.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, c in enumerate(['x', 'y', 'z', 'intensity'])]
    m.point_step, m.row_step, m.is_dense = 16, 16 * len(points), True
    m.data = np.ascontiguousarray(points, '<f4').tobytes()
    return m


def rows(points):
    return sorted(tuple(float(v) for v in p) for p in np.asarray(points, np.float32).reshape(-1, 4))


class AskMissingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_ask_missing')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def now(self):
        return time.monotonic()

    def test_parts_through_the_relay(self):
        n = self.node
        parts = P.Parts(ME, [NODE, ME], 77)  # robot9's side
        handed, team_known, terrain_in, asked, pieces_sent = [], [], [], [], []
        out = {None: n.create_publisher(UInt8MultiArray, '/%s/skid/out/coop_parts' % ME, 200),
               P.REQUEST: n.create_publisher(UInt8MultiArray, '/%s/skid/out/coop_ask_to_%s' % (ME, NODE), 50),
               P.PIECE: n.create_publisher(UInt8MultiArray, '/%s/skid/out/coop_piece_to_%s' % (ME, NODE), 50)}
        out[P.ACK] = out[P.REQUEST]
        out_self = n.create_publisher(Odometry, '/%s/skid/out/coop_self' % ME, 20)

        def send(messages):
            for to, kind, data in messages:
                if kind == P.PIECE:
                    pieces_sent.append(len(data))
                out[None if to is None else kind].publish(bytes_msg(data))

        def on_link(msg, name):
            if name.startswith('coop_ask'):
                asked.append(len(msg.data))
            messages, got = parts.receive(NODE, bytes(msg.data), self.now())
            send(messages)
            handed.extend(a for _, a in got)

        for name in ('coop_parts', 'coop_ask_to_' + ME, 'coop_piece_to_' + ME):
            n.create_subscription(UInt8MultiArray, '/%s/skid/link/%s/%s' % (ME, NODE, name),
                                  lambda m, name=name: on_link(m, name), 200)
        n.create_subscription(Odometry, '/%s/skid/link/%s/coop_self' % (ME, NODE),
                              lambda m: parts.hear(NODE, self.now()), 20)
        n.create_subscription(PointCloud2, '/%s/gbplanner/coop/team_known' % NODE, team_known.append, 200)
        n.create_subscription(UInt8MultiArray, '/%s/skid/link/%s/coop_terrain' % (NODE, ME), terrain_in.append, 200)
        merge = n.create_publisher(CommergeMapMergeState, '/%s/skid/map_merge/state' % NODE, 2)
        own_known = n.create_publisher(PointCloud2, '/%s/gbplanner/coop/known' % NODE, 200)
        own_self = n.create_publisher(Odometry, '/%s/gbplanner/coop/self' % NODE, 20)
        own_terrain = n.create_publisher(UInt8MultiArray, '/%s/coop/terrain_out' % NODE, 200)

        def run(seconds, until=lambda: False):
            """robot9 lives: its pose and robot1's planner pose twice a second, its Parts' tick four times"""
            end = time.monotonic() + seconds
            k = 0
            while time.monotonic() < end and not until():
                if k % 2 == 0:
                    for pub, frame in ((out_self, ME + '/map'), (own_self, NODE + '/map')):
                        o = Odometry()
                        o.header.frame_id, o.header.stamp = frame, n.get_clock().now().to_msg()
                        o.pose.pose.orientation.w = 1.0
                        pub.publish(o)
                send(parts.tick(self.now()))
                k += 1
                step = time.monotonic() + 0.25
                while time.monotonic() < step:
                    rclpy.spin_once(n, timeout_sec=0.02)
            return until()

        # the relay finds an outbox when it has a publisher, and coop_view subscribes its delivered topics
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline and not (
                all(p.get_subscription_count() for p in (merge, own_known, own_self, own_terrain, out_self,
                                                         out[None], out[P.REQUEST], out[P.PIECE]))
                and n.count_publishers('/%s/skid/out/coop_parts' % NODE)):
            run(0.5)
        self.assertEqual(n.count_publishers('/%s/skid/out/coop_known' % NODE), 0)  # replaced by coop_parts
        self.assertEqual(n.count_publishers('/%s/skid/out/coop_ask_to_%s' % (NODE, ME)), 1)
        self.assertEqual(n.count_publishers('/%s/skid/out/coop_piece_to_%s' % (NODE, ME)), 1)

        # the relay was started with ask_missing by its launch file
        client = n.create_client(GetParameters, '/skid_link_relay/get_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=20.0))
        future = client.call_async(GetParameters.Request(names=['ask_missing']))
        rclpy.spin_until_future_complete(n, future, timeout_sec=20.0)
        self.assertTrue(future.result().values[0].bool_value)

        m = CommergeMapMergeState()
        m.header.stamp = n.get_clock().now().to_msg()
        m.anchor_robot = NODE
        m.aligned_robots = [NODE, ME]
        m.local_map_frames = [NODE + '/map', ME + '/map']
        m.transforms_common_from_local = [Transform(), Transform()]
        for tr in m.transforms_common_from_local:
            tr.rotation.w = 1.0
        m.accepted_alignment_count = 1
        merge.publish(m)
        run(3.0)  # the relay holds a new topic's first messages for 2 s; the join comes at coop_view's next tick

        # robot1 -> robot9: its own map and terrain, numbered, whole
        mine = cells(4, start=500, value=2.0)
        own_known.publish(cloud(mine, NODE + '/map', n.get_clock().now().to_msg()))
        ground = terrain([(1, 2), (3, 4), (40, 5)], 12, sender=NODE)
        own_terrain.publish(bytes_msg(ground))
        self.assertTrue(run(20.0, lambda: len(handed) >= 2), 'robot9 did not get the map and the terrain of robot1')
        got_map = [a for a in handed if a.stream == P.MAP]
        got_terrain = [a for a in handed if a.stream == P.TERRAIN]
        self.assertEqual((len(got_map), len(got_terrain)), (1, 1))
        self.assertEqual(rows(got_map[0].data), rows(mine))
        self.assertEqual(got_map[0].frame, NODE + '/map')
        self.assertEqual(bytes(got_terrain[0].data), ground)

        # robot9 -> robot1: three map announcements, the second lost on the way
        sent = [cells(5, start=0), cells(7, start=100), cells(3, start=200)]
        for i, c in enumerate(sent):
            messages = parts.announce(P.MAP, 10.0 + i, ME + '/map', c, self.now())
            if i != 1:
                send(messages)
            run(0.5)
        everything = rows(np.vstack(sent))

        def all_cells():
            return rows(np.vstack([np.frombuffer(bytes(k.data), '<f4').reshape(-1, 4) for k in team_known])) \
                if team_known else []

        self.assertTrue(run(40.0, lambda: all_cells() == everything),
                        'the planner of robot1 has %d of %d cells; asked %d times, %d pieces sent'
                        % (len(all_cells()), len(everything), len(asked), len(pieces_sent)))
        self.assertGreaterEqual(len(asked), 1)        # robot1 asked on coop_ask_to_robot9, through the relay
        self.assertGreaterEqual(len(pieces_sent), 1)  # and robot9 answered on coop_piece_to_robot1
        self.assertTrue(all(k.header.frame_id == ME + '/map' for k in team_known))

        # robot9's terrain comes out where coop_node reads a teammate's terrain
        theirs = terrain([(7, 7), (8, 9)], -30, sender=ME)
        send(parts.announce(P.TERRAIN, 0.0, '', theirs, self.now()))
        self.assertTrue(run(20.0, lambda: len(terrain_in) >= 1), 'no terrain of robot9 at robot1')
        self.assertEqual(bytes(terrain_in[0].data), theirs)

        with open(os.path.join(LOG_DIR, 'coop_view_%s.jsonl' % NODE)) as fh:
            events = [json.loads(line) for line in fh]
        names = [e['event'] for e in events]
        self.assertIn('asks', names)
        self.assertIn('gaps_closed', names)
        self.assertNotIn('no_parts_from', names)


class LaunchRemapsTheTerrain(unittest.TestCase):
    """coop_node.launch.py: as the coop_node block of skid_robot.launch (ROS 1); coop_view.launch.py: as coop_view.launch.
    The running nodes with the variable on: test_ask_missing_wiring_launch.py."""

    def load(self, name):
        path = os.path.join(get_package_share_directory('skid_coop'), 'launch', name + '.launch.py')
        spec = importlib.util.spec_from_file_location(name + '_launch', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    def test_view_parameter(self):
        mod = self.load('coop_view')
        before = os.environ.get('SKID_COOP_ASK_MISSING')
        try:
            os.environ['SKID_COOP_ASK_MISSING'] = 'on'
            self.assertIs(mod.view_params('robot2', 'robot1', 'on', '2.0', '').get('ask_missing'), True)
            for value in ('off', None):  # off and not set: no parameter, the node's default (false)
                if value is None:
                    del os.environ['SKID_COOP_ASK_MISSING']
                else:
                    os.environ['SKID_COOP_ASK_MISSING'] = value
                self.assertNotIn('ask_missing', mod.view_params('robot2', 'robot1', 'on', '2.0', ''))
        finally:
            if before is not None:
                os.environ['SKID_COOP_ASK_MISSING'] = before

    def test_terrain_remap(self):
        mod = self.load('coop_node')
        before = os.environ.get('SKID_COOP_ASK_MISSING')
        try:
            os.environ['SKID_COOP_ASK_MISSING'] = 'on'
            self.assertEqual(mod.terrain_remap('robot2'), [('/robot2/skid/out/coop_terrain', '/robot2/coop/terrain_out')])
            os.environ['SKID_COOP_ASK_MISSING'] = 'off'
            self.assertEqual(mod.terrain_remap('robot2'), [])
            del os.environ['SKID_COOP_ASK_MISSING']
            self.assertEqual(mod.terrain_remap('robot2'), [])
        finally:
            if before is not None:
                os.environ['SKID_COOP_ASK_MISSING'] = before


@launch_testing.post_shutdown_test()
class AskMissingExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
