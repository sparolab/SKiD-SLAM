#!/usr/bin/env python3
# heha_robot_bridge.py of robot2 (robot1 is the server, robot3 a beacon), SKID_HEHA_FRAMES=merge, poses over the link.
# Before its merge state has the server: its odometry and scans go to its own HEHA, a parking pose goes to the server
# through the link's outbox, HEHA's waypoints of the team are not used. With a start signal the planner of its own HEHA gets
# the odometry from the first true on; the mapping node has it, and the scans, from the beginning.
# After: odometry and scans go to the outbox in the server's frame (T_team_from_robot2 = inverse of the state's
# T_robot2_from_robot1); a teammate's points are masked out with the pose the link delivered; the team HEHA's waypoint
# from the link is given to the waypoint chain in robot2's own frame; a waypoint stamped earlier than one already
# used is dropped.
import json
import os
import time
import unittest

import numpy as np
import rospy
import rostest
from geometry_msgs.msg import PointStamped, Transform
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
from skid_msgs.msg import CommergeMapMergeState


def cloud(points, stamp):
    msg = PointCloud2()
    msg.header.stamp, msg.header.frame_id = stamp, 'map'
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(n, 4 * k, PointField.FLOAT32, 1) for k, n in enumerate('xyz')]
    msg.point_step, msg.row_step, msg.is_dense = 12, 12 * len(points), True
    msg.data = np.asarray(points, dtype=np.float32).tobytes()
    return msg


def xyz(msg):
    return np.frombuffer(msg.data, dtype=np.float32).reshape(-1, 3)


def odometry(x, y, z, stamp, frame='map'):
    msg = Odometry()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = x, y, z
    msg.pose.pose.orientation.w = 1.0
    return msg


class BridgeMergeTest(unittest.TestCase):
    def wait(self, condition, seconds=15.0):
        deadline = time.time() + seconds
        while time.time() < deadline and not condition():
            time.sleep(0.05)
        return condition()

    def test_join(self):
        got, began = {}, rospy.get_time()   # the log is appended to: an earlier run of this test may have left lines
        self.assertTrue(self.wait(lambda: os.path.exists('/tmp/skid_heha_bridge_test/robot2_heha_bridge.jsonl')))

        def recorder(key):
            return lambda m: got.setdefault(key, []).append(m)

        subs = [rospy.Subscriber('/robot2/skid/out/heha_odom_to_robot1', Odometry, recorder('odom_out')),
                rospy.Subscriber('/robot2/skid/out/heha_scan_to_robot1', PointCloud2, recorder('scan_out')),
                rospy.Subscriber('/heha_solo/robot2/robot2/state_estimation', Odometry, recorder('solo_odom')),
                rospy.Subscriber('/heha_solo/robot2/robot2/state_estimation_planner', Odometry, recorder('planner_odom')),
                rospy.Subscriber('/heha_solo/robot2/robot2/registered_scan', PointCloud2, recorder('solo_scan')),
                rospy.Subscriber('/heha/robot2/state_estimation', Odometry, recorder('direct_odom')),
                rospy.Subscriber('/heha/robot2/registered_scan', PointCloud2, recorder('direct_scan')),
                rospy.Subscriber('/robot2/way_point_raw_frame_raw', PointStamped, recorder('waypoint'))]
        odom = rospy.Publisher('/robot2/state_estimation', Odometry, queue_size=20)
        scan = rospy.Publisher('/robot2/registered_scan', PointCloud2, queue_size=20)
        state = rospy.Publisher('/robot2/skid/map_merge/state', CommergeMapMergeState, queue_size=2)
        team_wp = rospy.Publisher('/robot2/skid/link/robot1/heha_wp_to_robot2', PointStamped, queue_size=10)
        solo_wp = rospy.Publisher('/heha_solo/robot2/robot2/way_point', PointStamped, queue_size=10)
        mate = rospy.Publisher('/robot2/skid/link/robot1/heha_odom_to_robot2', Odometry, queue_size=20)
        start = rospy.Publisher('/robot2/start_exploration_look_around', Bool, queue_size=1, latch=True)
        self.assertTrue(self.wait(lambda: all(p.get_num_connections() > 0 for p in (odom, scan, state, team_wp, solo_wp,
                                                                                   mate, start))), 'the bridge is not up')
        # a ring of points 5 m from the robot and four on the teammate, which stands at (4, 2) in robot2's map
        ring = [[1 + 5 * np.cos(a), 2 + 5 * np.sin(a), 0.2] for a in np.linspace(0, 2 * np.pi, 40, endpoint=False)]
        on_mate = [[4.0, 2.0, 0.3], [4.1, 2.0, 0.5], [3.9, 2.1, 0.4], [4.0, 1.9, 0.2]]

        def step(i):
            stamp = rospy.Time(1000 + i * 0.1)
            odom.publish(odometry(1.0, 2.0, 0.7, stamp))
            # the teammate's pose in the team frame (robot1's map): robot2's (4, 2) is (-6, 2) there
            mate.publish(odometry(-6.0, 2.0, 0.7, stamp))
            scan.publish(cloud(ring + on_mate, stamp))
            time.sleep(0.05)

        # before the merge; the start signal is false while the robot turns, then true
        start.publish(Bool(data=False))
        for i in range(10):
            step(i)
        self.assertTrue(self.wait(lambda: len(got.get('solo_odom', [])) > 5 and len(got.get('solo_scan', [])) > 5))
        self.assertNotIn('planner_odom', got)
        start.publish(Bool(data=True))
        time.sleep(0.5)
        for i in range(10, 20):
            step(i)
        self.assertTrue(self.wait(lambda: len(got.get('planner_odom', [])) > 5), 'its planner gets no odometry')
        self.assertGreaterEqual(got['planner_odom'][0].header.stamp.to_sec(), 1001.0 - 1e-6)
        start.publish(Bool(data=False))   # the signal is a start, not a gate: a later false holds nothing
        time.sleep(0.2)
        wp = PointStamped()
        wp.header.stamp, wp.point.x, wp.point.y = rospy.Time(1001.0), -5.0, 2.0
        team_wp.publish(wp)  # not used: the robot is not in the team frame yet
        solo = PointStamped()
        solo.header.stamp, solo.point.x, solo.point.y = rospy.Time(1001.0), 3.0, 3.0
        solo_wp.publish(solo)
        self.assertTrue(self.wait(lambda: len(got.get('waypoint', [])) >= 1), 'its own HEHA does not drive it')
        self.assertEqual([(m.point.x, m.point.y) for m in got['waypoint']], [(3.0, 3.0)])
        self.assertGreater(len(got.get('solo_odom', [])), 5)
        self.assertGreater(len(got.get('solo_scan', [])), 5)
        self.assertEqual(len(xyz(got['solo_scan'][-1])), len(ring) + len(on_mate))  # its own HEHA: no mask
        self.assertNotIn('scan_out', got)
        self.assertTrue(self.wait(lambda: len(got.get('odom_out', [])) >= 1, 5.0), 'no parking pose for the team HEHA')
        park = got['odom_out'][0].pose.pose.position  # bounds/min + (1, 1, 1 + sensor_height 0.70)
        self.assertAlmostEqual(park.x, -49.0, places=3)
        self.assertAlmostEqual(park.y, -39.0, places=3)
        self.assertAlmostEqual(park.z, -5.0 + 1.0 + 0.70, places=3)

        # its merging node aligns it with the server: robot1's map origin is at (10, 0, 0) of robot2's map
        msg = CommergeMapMergeState()
        msg.aligned_robots = ['robot2', 'robot1']
        own, server = Transform(), Transform()
        own.rotation.w = server.rotation.w = 1.0
        server.translation.x = 10.0
        msg.transforms_common_from_local = [own, server]
        got.pop('odom_out')
        state.publish(msg)
        time.sleep(2.0)  # keyframes replayed, then the hold
        got.pop('scan_out', None)
        got.pop('odom_out', None)
        for i in range(20, 40):
            step(i)
        self.assertTrue(self.wait(lambda: len(got.get('scan_out', [])) >= 5), 'no scan to the server after the join')
        live = [m for m in got['odom_out'] if abs(m.pose.pose.position.x + 49.0) > 1e-3]
        self.assertGreater(len(live), 5)
        self.assertAlmostEqual(live[-1].pose.pose.position.x, -9.0, places=4)  # (1, 2) of robot2 in robot1's map
        self.assertAlmostEqual(live[-1].pose.pose.position.y, 2.0, places=4)
        self.assertEqual(live[-1].child_frame_id, 'robot2/heha_sensor')
        points = xyz(got['scan_out'][-1])
        # the ring in the server's frame (+ the seed disc of the first scans is long over); the teammate's points gone
        self.assertEqual(len(points), len(ring))
        np.testing.assert_allclose(points.mean(axis=0), [-9.0, 2.0, 0.2], atol=1e-3)
        self.assertNotIn('direct_odom', got)  # nothing goes to the team HEHA's topics past the link
        self.assertNotIn('direct_scan', got)

        # the team HEHA's waypoint, from the link, in robot2's own frame; an older one is dropped
        got.pop('waypoint')
        for stamp, x in ((1010.0, -5.0), (1009.0, -7.0), (1011.0, -4.0)):
            wp = PointStamped()
            wp.header.stamp, wp.point.x, wp.point.y = rospy.Time(stamp), x, 2.0
            team_wp.publish(wp)
            time.sleep(0.3)
        solo_wp.publish(solo)  # its own HEHA no longer drives it
        time.sleep(0.5)
        self.assertEqual([(round(m.point.x, 4), round(m.point.y, 4), m.header.frame_id) for m in got.get('waypoint', [])],
                         [(5.0, 2.0, 'map'), (6.0, 2.0, 'map')])
        # the log: the frame once, the join, and the goals with the robot's own pose beside them
        log = [json.loads(line) for line in open('/tmp/skid_heha_bridge_test/robot2_heha_bridge.jsonl')]
        log = [e for e in log if e['sim_s'] >= began]
        self.assertEqual(len([e for e in log if e['event'] == 'planner_started']), 1)
        frames = [e for e in log if e['event'] == 'frame']
        self.assertEqual(len(frames), 1)
        np.testing.assert_allclose(frames[0]['t'], [-10.0, 0.0, 0.0], atol=1e-3)
        self.assertEqual([e['event'] for e in log if e['event'] in ('frame', 'joined')], ['frame', 'joined'])
        goals = [e for e in log if e['event'] == 'waypoint']
        self.assertEqual([(e['source'], e['wp'][:2]) for e in goals],
                         [('solo', [3.0, 3.0]), ('team', [5.0, 2.0]), ('team', [6.0, 2.0])])
        self.assertEqual(goals[-1]['pose'][:3], [1.0, 2.0, 0.7])
        self.assertTrue(all(a['sim_s'] <= b['sim_s'] for a, b in zip(log, log[1:])))
        del subs


if __name__ == '__main__':
    rospy.init_node('bridge_merge_test')
    rostest.rosrun('skid_heha', 'bridge_merge', BridgeMergeTest)
