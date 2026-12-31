#!/usr/bin/env python3
"""pair.test: two M-TARE planners as mtare.launch starts them, on stand-in inputs and with every message delivered.
Each must stay up, tell the team its position in the shared frame (its spawn pose in x, y; in z its LiDAR's height
above the ground, so both robots' ground is z = 0; pair_mine.test: above the scene's height of the ground there), take the other to be in communication, and give its navigation a
waypoint in its own frame: one that the environment's frame relay (started here with the environment's own line) passes
on, under the robot's frame name."""
import json
import os
import sys
import unittest

import rospy
import rostest
from geometry_msgs.msg import PointStamped

LEVEL = {'robot1': (4.9, -45.3, 0.0), 'robot2': (-20.0, -27.0, 0.0)}      # start x, y; height of the ground there
MINE = {'robot1': (6.0, 1.0, -0.734), 'robot2': (140.0, 3.0, 0.739)}
HEIGHT = {'robot1': (0.4877, 0.75, 0.75), 'robot2': (0.45, 1.04, 1.04)}   # LiDAR above origin, above ground; viewpoint height


class Pair(unittest.TestCase):
    def test_pair(self):
        rospy.init_node('test_mtare_pair')
        log_dir = rospy.get_param('~log_dir')
        starts = MINE if rospy.get_param('~scenario') == 'mine' else LEVEL
        seen = {'position': {}, 'waypoint': {}, 'relayed': {}}
        subs = []
        for robot in starts:
            subs.append(rospy.Subscriber('/%s/skid/out/mtare_position' % robot, PointStamped,
                                         lambda m, r=robot: seen['position'].__setitem__(r, m)))
            subs.append(rospy.Subscriber('/%s/way_point_raw_frame_raw' % robot, PointStamped,
                                         lambda m, r=robot: seen['waypoint'].__setitem__(r, m)))
            subs.append(rospy.Subscriber('/%s/way_point_raw' % robot, PointStamped,
                                         lambda m, r=robot: seen['relayed'].__setitem__(r, m)))
        end = rospy.Time.now() + rospy.Duration(90.0)
        flags = {}
        while rospy.Time.now() < end and not rospy.is_shutdown():
            for robot in starts:
                path = os.path.join(log_dir, robot + '_mtare_cycle.jsonl')
                lines = open(path).read().splitlines() if os.path.exists(path) else []
                if len(lines) > 1:      # the last line may be half written
                    flags[robot] = json.loads(lines[-2])['in_comms']
            if (len(seen['relayed']) == 2 and len(seen['position']) == 2
                    and all(flags.get(r) == [1, 1] for r in starts)):
                break
            rospy.sleep(0.5)
        for robot, (x, y, ground) in starts.items():
            self.assertIn(robot, seen['position'], 'no position of %s to the team' % robot)
            p = seen['position'][robot].point
            self.assertAlmostEqual(p.x, x, places=2)
            self.assertAlmostEqual(p.y, y, places=2)
            above_origin, above_ground, viewpoint = HEIGHT[robot]
            self.assertAlmostEqual(p.z, above_ground + ground, places=2)
            self.assertEqual(rospy.get_param('/%s/mtare/frame/ground_under_start' % robot), ground)
            self.assertEqual(flags.get(robot), [1, 1], '%s does not take its teammate to be in communication' % robot)
            self.assertIn(robot, seen['waypoint'], 'no waypoint of %s' % robot)
            w = seen['waypoint'][robot]
            self.assertEqual(w.header.frame_id, 'map')       # the only name the environment's frame relay takes
            self.assertIn(robot, seen['relayed'], 'the frame relay passed no waypoint of %s on' % robot)
            self.assertEqual(seen['relayed'][robot].header.frame_id, robot + '/map')
            self.assertLess(max(abs(w.point.x), abs(w.point.y)), 16.0)    # inside the walls around its own origin
            # a viewpoint stands its height above the ground: in the own frame that far above the own ground
            self.assertAlmostEqual(w.point.z, above_origin - above_ground + viewpoint, delta=0.15)
        # the record of the lookahead point: each planner's three topics (the shared frame's) reach its recorder
        end = rospy.Time.now() + rospy.Duration(20.0)
        lines = {}
        while rospy.Time.now() < end and len(lines) < 2 and not rospy.is_shutdown():
            for robot in starts:
                path = os.path.join(log_dir, robot + '_lookahead.jsonl')
                got = open(path).read().splitlines() if os.path.exists(path) else []
                if len(got) > 1:
                    lines[robot] = json.loads(got[-2])
            rospy.sleep(0.5)
        self.assertEqual(sorted(lines), sorted(starts), 'a robot without a line of the lookahead record')
        for robot, e in lines.items():
            self.assertEqual(e['planner'], 'mtare')
            self.assertGreater(e['robot_to_lookahead_m'], 0.0)


if __name__ == '__main__':
    rostest.rosrun('skid_mtare', 'test_pair', Pair, sys.argv)
