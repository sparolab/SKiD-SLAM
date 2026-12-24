"""coop_node (ROS 2) on a scripted input: a teammate's team_known messages add up (the node's only run behaviour) or,
with the TEST ONLY test_replace_mate_map:=true, each replaces the ones before (the ROS 1 node of 388f144).

Two nodes, /robot1 (as in a run) and /robot3 (test_replace_mate_map:=true), each with the teammate robot2, on
simulated time. The launch file has no switch for it (checked below).
The merge reports the join (fusion_complete), so with release_on_arrival the meeting's auction waits for a moved pose
graph or fusion_wait_s (30 s); meanwhile every team_known message is logged (fusion_team_known, with the cells the node
holds of the teammate). Then the 30 s pass and the auction starts (fusion_wait_timeout, a round).
"""
import json
import os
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
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState
from geometry_msgs.msg import Transform

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_test_')
CONFIG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'envs', 'common', 'ros1',
                                      'skid_hardware', 'config', 'coop'))


def node(robot, extra):
    params = {'robot': robot, 'mates': 'robot2', 'platform': 'scout', 'config_dir': CONFIG, 'log_dir': LOG_DIR,
              'use_sim_time': True, 'release_on_arrival': True}
    params.update(extra)
    return launch_ros.actions.Node(package='skid_coop', executable='coop_node', name='coop_node', namespace=robot,
                                   output='screen', parameters=[params])


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        node('robot1', {}),
        node('robot3', {'test_replace_mate_map': True}),
        launch_testing.actions.ReadyToTest()]), {}


def stamp(t):
    return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def cells(n, x0):
    pts = np.zeros((n, 4), np.float32)
    pts[:, 0] = x0 + 0.8 * np.arange(n)
    pts[:, 3] = 1.0
    msg = PointCloud2()
    msg.header.frame_id = 'robot2/map'
    msg.height, msg.width = 1, n
    msg.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, c in enumerate(['x', 'y', 'z', 'intensity'])]
    msg.point_step, msg.row_step = 16, 16 * n
    msg.is_dense = True
    msg.data = pts.tobytes()
    return msg


def events(robot):
    path = os.path.join(LOG_DIR, 'coop_cbba_%s.jsonl' % robot)
    if not os.path.isfile(path):
        return []
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


class CoopNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_coop_node')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_team_known_adds_up(self):
        n = self.node
        clock = n.create_publisher(Clock, '/clock', 10)
        pubs = {}
        for r in ('robot1', 'robot3'):
            pubs[r] = dict(
                odom=n.create_publisher(Odometry, '/%s/gbplanner/odometry' % r, 20),
                merge=n.create_publisher(CommergeMapMergeState, '/%s/skid/map_merge/state' % r, 5),
                frame=n.create_publisher(TransformStamped, '/%s/gbplanner/coop/mate_frame' % r, 20),
                known=n.create_publisher(PointCloud2, '/%s/gbplanner/coop/team_known' % r, 200))
        t = [100.0]

        def step(seconds, publish=None):
            end = t[0] + seconds
            while t[0] < end - 1e-9:
                t[0] = round(t[0] + 0.1, 3)
                clock.publish(Clock(clock=stamp(t[0])))
                for r in pubs:
                    o = Odometry()
                    o.header.stamp, o.header.frame_id = stamp(t[0]), '%s/map' % r
                    o.pose.pose.orientation.w = 1.0
                    pubs[r]['odom'].publish(o)
                self.spin(0.03)
            if publish:
                for r in pubs:
                    publish(r)
                self.spin(0.3)

        deadline = time.time() + 30
        while time.time() < deadline and not all(p['known'].get_subscription_count() > 0 and
                                                 p['merge'].get_subscription_count() > 0 for p in pubs.values()):
            self.spin(0.1)
        step(1.0)

        def merge(r):
            m = CommergeMapMergeState()
            m.header.stamp = stamp(t[0])
            m.anchor_robot = r
            m.aligned_robots = [r, 'robot2']
            m.local_map_frames = ['%s/map' % r, 'robot2/map']
            m.transforms_common_from_local = [Transform(), Transform()]
            for tr in m.transforms_common_from_local:
                tr.rotation.w = 1.0
            m.accepted_alignment_count = 1
            pubs[r]['merge'].publish(m)
            f = TransformStamped()
            f.header.stamp, f.header.frame_id, f.child_frame_id = stamp(t[0]), 'robot2/map', '%s/map' % r
            f.transform.rotation.w = 1.0
            pubs[r]['frame'].publish(f)

        step(0.5, merge)
        step(1.0)

        def known(n_cells, x0):
            def go(r):
                msg = cells(n_cells, x0)
                msg.header.stamp = stamp(t[0])
                pubs[r]['known'].publish(msg)
            return go

        step(1.0, known(100, 0.0))   # the backlog at the join
        step(1.0, known(50, 200.0))  # the next 2 s of the teammate's map
        step(35.0)                   # past fusion_wait_s: the meeting's auction

        for r, want in (('robot1', [100, 150]), ('robot3', [100, 50])):
            ev = events(r)
            start = [e for e in ev if e['event'] == 'start']
            self.assertEqual(len(start), 1, r)
            # no switch in the start line (as the ROS 1 node), whatever the test-only parameter
            self.assertNotIn('keep_mate_map', start[0]['data'], r)
            self.assertNotIn('test_replace_mate_map', start[0]['data'], r)
            self.assertEqual(start[0]['data']['release_on_arrival'], True, r)
            got = [e['data']['cells'] for e in ev if e['event'] == 'fusion_team_known']
            self.assertEqual(got, want, (r, [e['event'] for e in ev if e['event'] != 'state']))
            names = [e['event'] for e in ev]
            self.assertIn('meeting_fusion_complete', names, r)
            self.assertIn('fusion_wait_timeout', names, r)
            self.assertIn('round', names, r)
            self.assertLess(names.index('meeting_fusion_complete'), names.index('fusion_wait_timeout'), r)
            # the state line once a second, on simulated time. This test does not wait for the node between clock
            # steps, so a line can be stamped one step late (event() reads the clock again, as in ROS 1); the A/B
            # replay (test/replay) checks the exact times.
            states = [e['stamp_s'] for e in ev if e['event'] == 'state']
            self.assertGreater(len(states), 30, r)
            gaps = sorted(round(b - a, 3) for a, b in zip(states, states[1:]))
            self.assertEqual(gaps[len(gaps) // 2], 1.0, (r, gaps))
            self.assertTrue(all(0.8 <= g <= 2.0 for g in gaps), (r, gaps))


class LaunchHasNoSwitch(unittest.TestCase):
    def test_no_mate_map_switch(self):
        """coop_node.launch.py sets neither the test-only parameter nor the old switch, whatever the environment."""
        import importlib.util
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('skid_coop'), 'launch', 'coop_node.launch.py')
        spec = importlib.util.spec_from_file_location('coop_node_launch', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        old = os.environ.get('SKID_COOP_KEEP_MATE_MAP')
        try:
            for value in (None, 'off', 'on'):
                if value is None:
                    os.environ.pop('SKID_COOP_KEEP_MATE_MAP', None)
                else:
                    os.environ['SKID_COOP_KEEP_MATE_MAP'] = value
                p = mod.coop_params('robot1', '1', 'robot2', 'scout', '', CONFIG)
                self.assertNotIn('keep_mate_map', p, value)
                self.assertNotIn('test_replace_mate_map', p, value)
        finally:
            if old is not None:
                os.environ['SKID_COOP_KEEP_MATE_MAP'] = old


@launch_testing.post_shutdown_test()
class CoopNodeExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
