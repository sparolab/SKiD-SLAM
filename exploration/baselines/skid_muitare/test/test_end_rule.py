#!/usr/bin/env python3
"""end_rule.test: SKID_TARE_END in the planner itself. Three planners of MUI-TARE (tare_team) with their helpers, each in
a closed room with nothing to explore (end_inputs.py) and without the team's server, so that each plans alone, on a clock
ten times faster than the wall's:
  robot7, no parameter: upstream's own rule ends the exploration in the first cycles (5 s after the start)
  robot8, never: the flag stays false
  robot9, guard: the flag stays false until 300 s after the planner's start and is set then
Each planner publishes its flag once per planning cycle (exploration_finish)."""
import sys
import unittest

import rospy
import rostest
from std_msgs.msg import Bool

ROBOTS = {'robot7': None, 'robot8': 'never', 'robot9': 'guard'}
NODE = '/%s/sensor_coverage_planner/tare_planner_node/'


class Flag:
    def __init__(self, robot):
        self.first = self.last = self.true_at = None     # times of the first and the latest message, and of the first true
        self.count = self.true_count = 0
        self.sub = rospy.Subscriber('/%s/sensor_coverage_planner/exploration_finish' % robot, Bool, self.message, queue_size=50)

    def message(self, m):
        t = rospy.get_time()
        self.first = t if self.first is None else self.first
        self.last, self.count = t, self.count + 1
        if m.data:
            self.true_count += 1
            self.true_at = t if self.true_at is None else self.true_at


class EndRule(unittest.TestCase):
    def test_the_three_rules(self):
        rospy.init_node('test_muitare_end_rule')
        flags = {robot: Flag(robot) for robot in ROBOTS}
        while not rospy.is_shutdown():
            firsts = [f.first for f in flags.values()]
            if None not in firsts and rospy.get_time() > max(firsts) + 365.0:
                break
            rospy.sleep(1.0)
        for robot, rule in ROBOTS.items():
            self.assertEqual(rospy.get_param(NODE % robot + 'skid_exploration_end', None), rule, robot)
            self.assertFalse(rospy.get_param(NODE % robot + 'kUseFrontier'), robot)
            f = flags[robot]
            self.assertGreater(f.count, 30, '%s: the planner did not keep planning' % robot)
            self.assertGreater(f.last, f.first + 350.0, '%s: the planner stopped publishing its flag' % robot)
        own, never, guard = flags['robot7'], flags['robot8'], flags['robot9']
        # upstream's own lines: over within the first cycles, and it stays over
        self.assertIsNotNone(own.true_at, 'upstream: the exploration never ended in a room with nothing to explore')
        self.assertLess(own.true_at - own.first, 60.0)
        self.assertGreater(own.true_count, 0.7 * own.count)
        # never: the flag was not set once in more than 350 s
        self.assertIsNone(never.true_at)
        # guard: not before 300 s after the planner's start, then set. Counted here from the planner's first flag, which
        # follows its start by a cycle or two; on a busy computer a second of delay is ten seconds of this clock
        self.assertIsNotNone(guard.true_at, 'guard: the exploration did not end after 300 s')
        self.assertGreater(guard.true_at - guard.first, 265.0)
        self.assertLess(guard.true_at - guard.first, 350.0)


if __name__ == '__main__':
    rostest.rosrun('skid_muitare', 'test_end_rule', EndRule, sys.argv)
