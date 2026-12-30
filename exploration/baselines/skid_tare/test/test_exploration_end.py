#!/usr/bin/env python3
"""exploration_end_log.py without ROS: the start, the first completion with the distance driven until then, a planner
that opens the exploration again (M-TARE can), a standing robot, and flags before any odometry."""
import importlib.util
import os
import unittest

spec = importlib.util.spec_from_file_location('end_log', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts', 'exploration_end_log.py'))
end_log = importlib.util.module_from_spec(spec)
spec.loader.exec_module(end_log)


class EndLog(unittest.TestCase):
    def test_completed_with_the_distance_until_then(self):
        log = end_log.EndLog()
        self.assertEqual(log.position(7.0, (0.0, 0.0, 0.5)), [{'t': 7.0, 'event': 'start', 'distance_m': 0.0}])
        self.assertEqual(log.flag(8.0, False), [])
        for i in range(1, 11):
            self.assertEqual(log.position(7.0 + i, (float(i), 0.0, 0.5)), [])
        self.assertEqual(log.flag(17.5, True), [{'t': 17.5, 'event': 'completed', 'since_start_s': 10.5, 'distance_m': 10.0}])
        self.assertEqual(log.flag(18.5, True), [])                       # said once
        log.position(19.0, (13.0, 4.0, 0.5))
        self.assertEqual(log.flag(20.0, False), [{'t': 20.0, 'event': 'open_again', 'since_start_s': 13.0, 'distance_m': 15.0}])
        self.assertEqual(log.flag(30.0, True)[0]['event'], 'completed')

    def test_a_standing_robot_adds_nothing(self):
        log = end_log.EndLog()
        log.position(0.0, (1.0, 1.0, 0.0))
        for i in range(1000):
            log.position(0.1 * i, (1.0 + 0.01 * (i % 2), 1.0, 0.0))    # odometry noise of 1 cm
        self.assertEqual(log.distance, 0.0)

    def test_true_as_the_first_flag_is_written(self):
        log = end_log.EndLog()
        log.position(5.0, (0.0, 0.0, 0.0))
        self.assertEqual(log.flag(6.0, True), [{'t': 6.0, 'event': 'completed', 'since_start_s': 1.0, 'distance_m': 0.0}])

    def test_flags_before_any_odometry_are_not_written(self):
        log = end_log.EndLog()
        self.assertEqual(log.flag(1.0, True), [])
        log.position(2.0, (0.0, 0.0, 0.0))
        self.assertEqual(log.flag(3.0, True), [{'t': 3.0, 'event': 'completed', 'since_start_s': 1.0, 'distance_m': 0.0}])

    def test_the_first_waypoint_is_written_once(self):
        log = end_log.EndLog()
        log.position(5.0, (0.0, 0.0, 0.0))
        self.assertEqual(log.waypoint(6.5), [{'t': 6.5, 'event': 'waypoint', 'since_start_s': 1.5, 'distance_m': 0.0}])
        self.assertEqual(log.waypoint(7.0), [])

    def test_a_waypoint_before_any_odometry_is_written_after_the_start(self):
        log = end_log.EndLog()
        self.assertEqual(log.waypoint(2.0), [])
        self.assertEqual(log.waypoint(3.0), [])
        self.assertEqual([e['event'] for e in log.position(5.0, (0.0, 0.0, 0.0))], ['start', 'waypoint'])
        self.assertEqual(log.waypoint(6.0), [])

    def test_no_waypoint_no_line(self):
        log = end_log.EndLog()
        self.assertEqual([e['event'] for e in log.position(5.0, (0.0, 0.0, 0.0))], ['start'])
        self.assertEqual(end_log.line('robot1', 'mtare', {'t': 6.5, 'event': 'waypoint', 'since_start_s': 1.5, 'distance_m': 0.0}),
                         'robot1 mtare: first waypoint after the frame relay at t = 6.5 s')

    def test_the_printed_line(self):
        self.assertEqual(end_log.line('robot1', 'tare upstream', {'t': 412.0, 'event': 'completed', 'since_start_s': 405.0, 'distance_m': 231.5}),
                         'robot1 tare upstream: exploration completed at t = 412.0 s (405.0 s after its first odometry), 231.5 m driven')


class Lookahead(unittest.TestCase):
    def test_one_line_a_second_once_all_three_are_known(self):
        look = end_log.Lookahead()
        self.assertIsNone(look.lookahead(10.0, (4.0, 3.0)))          # no position, no waypoint yet
        look.position((0.0, 0.0, 0.7))
        self.assertIsNone(look.lookahead(10.2, (4.0, 3.0)))
        look.waypoint((6.4, 4.8))                                    # the same direction, pushed out to 8 m
        e = look.lookahead(10.4, (4.0, 3.0))
        self.assertEqual((e['t'], e['robot_to_lookahead_m'], e['robot_to_waypoint_m'], e['lookahead'], e['waypoint'], e['robot']),
                         (10.4, 5.0, 8.0, [4.0, 3.0], [6.4, 4.8], [0.0, 0.0]))
        self.assertIsNone(look.lookahead(11.0, (4.0, 3.0)))          # within the second
        look.position((1.0, 0.0))
        look.waypoint((4.0, 4.0))                                    # not pushed out: the waypoint is the lookahead point
        e = look.lookahead(11.4, (4.0, 4.0))
        self.assertEqual((e['robot_to_lookahead_m'], e['robot_to_waypoint_m']), (5.0, 5.0))
        self.assertIsNotNone(look.lookahead(5.0, (4.0, 4.0)))        # a clock that went back does not silence the record

class Cycle(unittest.TestCase):
    def test_no_line_before_the_first_message(self):
        self.assertIsNone(end_log.Cycle().line(9.0))

    def test_each_size_with_the_age_of_its_message(self):
        cycle = end_log.Cycle()
        cycle.count('uncovered_points', 12.0, 340)
        cycle.count('selected_viewpoint_points', 12.1, 3)
        cycle.count('cells_on_route', 12.1, 2)
        e = cycle.line(12.5)
        self.assertEqual((e['t'], e['uncovered_points'], e['uncovered_points_age_s']), (12.5, 340, 0.5))
        self.assertEqual((e['selected_viewpoint_points'], e['cells_on_route'], e['cells_on_route_age_s']), (3, 2, 0.4))
        self.assertEqual((e['uncovered_frontier_points'], e['uncovered_frontier_points_age_s']), (None, None))   # never came

    def test_a_cycle_without_a_message_shows_as_an_old_one(self):
        cycle = end_log.Cycle()
        cycle.count('cells_on_route', 12.0, 2)                       # a cycle the planner left early sends nothing
        cycle.count('selected_viewpoint_points', 12.0, 3)
        cycle.count('selected_viewpoint_points', 13.0, 1)
        e = cycle.line(13.5)
        self.assertEqual((e['cells_on_route'], e['cells_on_route_age_s']), (2, 1.5))
        self.assertEqual((e['selected_viewpoint_points'], e['selected_viewpoint_points_age_s']), (1, 0.5))

    def test_the_names_of_the_line(self):
        cycle = end_log.Cycle()
        cycle.count('uncovered_points', 1.0, 0)
        self.assertEqual(sorted(cycle.line(1.0)), sorted(['t'] + [n + s for n in end_log.CYCLE for s in ('', '_age_s')]))


class Firsts(unittest.TestCase):
    def test_the_first_message_of_each_input_once(self):
        firsts = end_log.Firsts()
        self.assertEqual(firsts.first('registered_scan', 8.2041, 8.1, 5120), {'t': 8.204, 'first': 'registered_scan', 'stamp': 8.1, 'points': 5120})
        self.assertIsNone(firsts.first('registered_scan', 8.3, 8.2, 5000))
        self.assertEqual(firsts.first('terrain_map', 9.0, 8.9, 0)['first'], 'terrain_map')     # an empty one is a first one too
        self.assertIsNone(firsts.first('terrain_map', 9.1, 9.0, 800))
        self.assertEqual(end_log.FIRSTS, ('registered_scan', 'terrain_map'))


if __name__ == '__main__':
    unittest.main()
