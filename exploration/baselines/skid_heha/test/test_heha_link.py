#!/usr/bin/env python3
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import heha_link  # noqa: E402

M, S, B = ['robot1', 'robot2'], 'robot1', ['robot3']


class TestTopics(unittest.TestCase):
    def test_member_sends_to_the_server_through_the_link(self):
        self.assertEqual(heha_link.member_topics('robot2', M, S),
                         {'scan': '/robot2/skid/out/heha_scan_to_robot1',
                          'waypoint': '/robot2/skid/link/robot1/heha_wp_to_robot2'})
        self.assertEqual(heha_link.odometry_outboxes('robot2', M, S, B),
                         {'robot1': '/robot2/skid/out/heha_odom_to_robot1'})

    def test_server_is_direct(self):
        self.assertEqual(heha_link.member_topics('robot1', M, S), {'scan': None, 'waypoint': None})
        # its pose still goes to the other HEHA robot, for the mask only
        self.assertEqual(heha_link.odometry_outboxes('robot1', M, S, B),
                         {'robot2': '/robot1/skid/out/heha_odom_to_robot2'})
        self.assertEqual(heha_link.odometry_outboxes('robot1', M, S, B, mask=False), {})

    def test_without_mask_only_the_server_gets_odometry(self):
        self.assertEqual(heha_link.odometry_outboxes('robot2', M, S, B, mask=False),
                         {'robot1': '/robot2/skid/out/heha_odom_to_robot1'})
        self.assertEqual(heha_link.odometry_outboxes('robot3', M, S, B, mask=False), {})

    def test_beacon_sends_its_pose_to_the_heha_robots(self):
        self.assertEqual(heha_link.odometry_outboxes('robot3', M, S, B),
                         {'robot1': '/robot3/skid/out/heha_odom_to_robot1',
                          'robot2': '/robot3/skid/out/heha_odom_to_robot2'})
        self.assertEqual(heha_link.mate_odometry_inboxes('robot3', M, S, B), {})

    def test_mask_reads_only_delivered_topics_of_its_own_robot(self):
        got = heha_link.mate_odometry_inboxes('robot2', M, S, B)
        self.assertEqual(got, {'robot1': '/robot2/skid/link/robot1/heha_odom_to_robot2',
                               'robot3': '/robot2/skid/link/robot3/heha_odom_to_robot2'})

    def test_server_adapters(self):
        self.assertEqual(heha_link.server_adapters('/heha', M, S), [
            ('odom', '/robot1/skid/link/robot2/heha_odom_to_robot1', '/heha/robot2/state_estimation'),
            ('scan', '/robot1/skid/link/robot2/heha_scan_to_robot1', '/heha/robot2/registered_scan'),
            ('waypoint', '/heha/robot2/way_point', '/robot1/skid/out/heha_wp_to_robot2')])

    def test_another_server(self):
        self.assertEqual(heha_link.member_topics('robot1', M, 'robot2')['scan'], '/robot1/skid/out/heha_scan_to_robot2')
        self.assertEqual(heha_link.server_adapters('/heha', M, 'robot2')[2],
                         ('waypoint', '/heha/robot1/way_point', '/robot2/skid/out/heha_wp_to_robot1'))

    def test_bad_teams(self):
        for members, server, beacons in ((M, 'robot3', []), (['robot1', 'robot1'], 'robot1', []),
                                         (M, S, ['robot2']), (M, S, ['robot3', 'robot3'])):
            with self.assertRaises(ValueError):
                heha_link.check(members, server, beacons)
        with self.assertRaises(ValueError):
            heha_link.member_topics('robot3', M, S)
        with self.assertRaises(ValueError):
            heha_link.odometry_outboxes('robot4', M, S, B)

    def test_names(self):
        self.assertEqual(heha_link.names('robot1,,robot2'), ['robot1', 'robot2'])
        self.assertEqual(heha_link.names(''), [])
        self.assertEqual(heha_link.names(None), [])


class TestNothingSkipsTheLink(unittest.TestCase):
    """Every topic a bridge of a robot other than the server uses for the team HEHA is one of the link's routes."""

    def test_routes_cover_every_topic(self):
        routes = heha_link.routes(M, S, B)
        self.assertEqual(sorted(routes), sorted([
            ('odom', 'robot1', 'robot2', 'heha_odom_to_robot2'), ('odom', 'robot2', 'robot1', 'heha_odom_to_robot1'),
            ('odom', 'robot3', 'robot1', 'heha_odom_to_robot1'), ('odom', 'robot3', 'robot2', 'heha_odom_to_robot2'),
            ('scan', 'robot2', 'robot1', 'heha_scan_to_robot1'), ('waypoint', 'robot1', 'robot2', 'heha_wp_to_robot2')]))
        outboxes = {heha_link.outbox(a, n) for _, a, _, n in routes}
        inboxes = {heha_link.inbox(b, a, n) for _, a, b, n in routes}
        for robot in M + B:
            for topic in heha_link.odometry_outboxes(robot, M, S, B).values():
                self.assertIn(topic, outboxes)
            for topic in heha_link.mate_odometry_inboxes(robot, M, S, B).values():
                self.assertIn(topic, inboxes)
        topics = heha_link.member_topics('robot2', M, S)
        self.assertIn(topics['scan'], outboxes)
        self.assertIn(topics['waypoint'], inboxes)
        for _, src, dst in heha_link.server_adapters('/heha', M, S):
            self.assertTrue(src in inboxes or dst in outboxes, (src, dst))

    def test_every_name_is_directed_to_the_robot_it_names(self):
        for _, a, b, name in heha_link.routes(['robot1', 'robot2', 'robot4'], 'robot2', ['robot3']):
            self.assertTrue(name.startswith(heha_link.PREFIXES))
            self.assertTrue(name.endswith('_to_' + b))
            self.assertNotEqual(a, b)

    def test_routes_without_mask(self):
        self.assertEqual(sorted(heha_link.routes(M, S, [], mask=False)), sorted([
            ('odom', 'robot2', 'robot1', 'heha_odom_to_robot1'), ('scan', 'robot2', 'robot1', 'heha_scan_to_robot1'),
            ('waypoint', 'robot1', 'robot2', 'heha_wp_to_robot2')]))


class TestNewest(unittest.TestCase):
    def test_older_waypoint_is_not_used(self):
        newest = heha_link.Newest()
        self.assertTrue(newest.take(10.0))
        self.assertTrue(newest.take(10.2))
        self.assertFalse(newest.take(10.1))   # held by the link, delivered after a newer one
        self.assertTrue(newest.take(10.2))    # the same stamp again is fine
        self.assertTrue(newest.take(11.0))

    def test_burst_in_order_ends_on_the_newest(self):
        newest = heha_link.Newest()
        used = [s for s in (1.0, 1.2, 1.4, 1.6) if newest.take(s)]
        self.assertEqual(used[-1], 1.6)


if __name__ == '__main__':
    unittest.main()
