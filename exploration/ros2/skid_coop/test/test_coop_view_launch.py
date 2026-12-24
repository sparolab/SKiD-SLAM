"""coop_view (ROS 2) on a scripted merge and link, simulated time.

robot1 with teammate robot2. Before the join, robot2's announcements are kept; the merge (robot2's frame 10 m along
x of robot1's) joins them at the next 0.5 s tick: coop/joined and skid/mates/robot2/joined go true (latched), the
teammate's frame is sent (mate_frame = robot2/map <- robot1/map), and the backlog follows as one team_known; later
announcements pass one by one. robot2's pose comes out in robot1's frame with its speed; robot1's own announcements
go to the outbox; the logs are written.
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
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState
from std_msgs.msg import Bool

LOG_DIR = tempfile.mkdtemp(prefix='skid_coop_view_test_')
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='skid_coop', executable='coop_view.py', name='coop_view', namespace='robot1', output='screen',
        parameters=[{'robot': 'robot1', 'mates': 'robot2', 'log_dir': LOG_DIR, 'use_sim_time': True}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {}


def stamp(t):
    return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def cloud(n, frame, t):
    pts = np.zeros((n, 4), np.float32)
    pts[:, 0] = np.arange(n)
    pts[:, 3] = 1.0
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp(t)
    m.height, m.width = 1, n
    m.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, c in enumerate(['x', 'y', 'z', 'intensity'])]
    m.point_step, m.row_step, m.is_dense = 16, 16 * n, True
    m.data = pts.tobytes()
    return m


class CoopViewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_coop_view')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def test_view(self):
        n = self.node
        got = {k: [] for k in ('joined', 'mate_joined', 'frame', 'known', 'mate', 'out_known', 'out_self')}
        n.create_subscription(Bool, '/robot1/coop/joined', lambda m: got['joined'].append(m.data), LATCHED)
        n.create_subscription(Bool, '/robot1/skid/mates/robot2/joined', lambda m: got['mate_joined'].append(m.data),
                              LATCHED)
        n.create_subscription(TransformStamped, '/robot1/gbplanner/coop/mate_frame', got['frame'].append, 20)
        n.create_subscription(PointCloud2, '/robot1/gbplanner/coop/team_known', got['known'].append, 200)
        n.create_subscription(Odometry, '/robot1/gbplanner/coop/mate', got['mate'].append, 20)
        n.create_subscription(PointCloud2, '/robot1/skid/out/coop_known', got['out_known'].append, 200)
        n.create_subscription(Odometry, '/robot1/skid/out/coop_self', got['out_self'].append, 20)
        clock = n.create_publisher(Clock, '/clock', 10)
        merge = n.create_publisher(CommergeMapMergeState, '/robot1/skid/map_merge/state', 2)
        own_known = n.create_publisher(PointCloud2, '/robot1/gbplanner/coop/known', 200)
        own_self = n.create_publisher(Odometry, '/robot1/gbplanner/coop/self', 20)
        mate_known = n.create_publisher(PointCloud2, '/robot1/skid/link/robot2/coop_known', 200)
        mate_self = n.create_publisher(Odometry, '/robot1/skid/link/robot2/coop_self', 20)
        pubs = (merge, own_known, own_self, mate_known, mate_self)
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and not all(p.get_subscription_count() for p in pubs):
            self.spin(0.1)
        t = [100.0]

        def advance(seconds):
            end = t[0] + seconds
            while t[0] < end - 1e-9:
                t[0] = round(t[0] + 0.1, 3)
                clock.publish(Clock(clock=stamp(t[0])))
                self.spin(0.03)
            self.spin(0.2)

        advance(1.0)
        self.assertEqual(got['joined'], [False])
        self.assertEqual(got['mate_joined'], [False])
        own_known.publish(cloud(4, 'robot1/map', t[0]))
        o = Odometry()
        o.header.frame_id, o.header.stamp = 'robot1/map', stamp(t[0])
        own_self.publish(o)
        mate_known.publish(cloud(5, 'robot2/map', 100.5))
        mate_known.publish(cloud(2, 'robot2/map', 100.7))
        advance(1.0)
        self.assertEqual(len(got['out_known']), 1)
        self.assertEqual(len(got['out_self']), 1)
        self.assertEqual(got['known'], [])  # kept until the join

        m = CommergeMapMergeState()
        m.header.stamp = stamp(t[0])
        m.anchor_robot = 'robot1'
        m.aligned_robots = ['robot1', 'robot2']
        m.local_map_frames = ['robot1/map', 'robot2/map']
        m.transforms_common_from_local = [Transform(), Transform()]
        for tr in m.transforms_common_from_local:
            tr.rotation.w = 1.0
        m.transforms_common_from_local[1].translation.x = 10.0
        m.accepted_alignment_count = 1
        merge.publish(m)
        advance(1.0)
        self.assertEqual(got['joined'], [False, True])
        self.assertEqual(got['mate_joined'], [False, True])
        self.assertGreaterEqual(len(got['frame']), 1)
        f = got['frame'][0]
        self.assertEqual((f.header.frame_id, f.child_frame_id), ('robot2/map', 'robot1/map'))
        self.assertAlmostEqual(f.transform.translation.x, -10.0, places=6)
        self.assertEqual([k.width for k in got['known']], [7])  # the backlog, at once
        self.assertEqual(got['known'][0].header.frame_id, 'robot2/map')

        mate_known.publish(cloud(3, 'robot2/map', t[0]))
        s = Odometry()
        s.header.frame_id, s.header.stamp = 'robot2/map', stamp(t[0])
        s.pose.pose.position.x, s.pose.pose.position.y = 1.0, 2.0
        s.twist.twist.linear.x = 0.7
        mate_self.publish(s)
        advance(0.5)
        self.assertEqual([k.width for k in got['known']], [7, 3])
        self.assertEqual(len(got['mate']), 1)
        p = got['mate'][0]
        self.assertEqual((p.header.frame_id, p.child_frame_id), ('robot1/map', 'robot2/map'))
        self.assertAlmostEqual(p.pose.pose.position.x, 11.0, places=6)
        self.assertAlmostEqual(p.pose.pose.position.y, 2.0, places=6)
        self.assertAlmostEqual(p.twist.twist.linear.x, 0.7, places=6)
        advance(2.5)
        self.assertGreaterEqual(len(got['frame']), 2)  # resent every period_s (2 s)

        with open(os.path.join(LOG_DIR, 'coop_view_robot1.jsonl')) as fh:
            events = [json.loads(line) for line in fh]
        names = [e['event'] for e in events]
        self.assertEqual(names[:3], ['config', 'mate_joined', 'joined'])
        self.assertEqual(events[1]['known_cells'], 7)
        self.assertAlmostEqual(events[1]['own_from_mate'][0][3], 10.0)
        with open(os.path.join(LOG_DIR, 'coop_known_robot1.bin'), 'rb') as fh:
            stamp_s, count = struct.unpack('<dI', fh.read(12))
        self.assertEqual(count, 4)
        self.assertGreater(stamp_s, 100.0)


@launch_testing.post_shutdown_test()
class CoopViewExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
