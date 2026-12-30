#!/usr/bin/env python3
"""server.test: the team's server and two robots' helpers as nodes; this test plays the two planners, each in its own
frame (robot2's turned by 0.5 rad and 30 m away), and the merge stage.
- Before a merge nobody is told anything.
- After it, robot1 is given a cell only robot2 has seen: its route ends there, over the joined roadmap, in robot1's
  frame; robot2 is told that this cell is not its own and gets its route in its own frame; both are told to hold."""
import json
import math
import os
import sys
import time
import unittest

import numpy as np
import rospy
import rostest
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src'))
from skid_muitare import submap as sm  # noqa: E402

TB = sm.planar(30.0, 5.0, 0.5, 0.2)
IB = sm.inverse(TB)


def b(p):
    return sm.transform(IB, p)


def cloud(points):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = 'map', rospy.Time.now()
    m.height, m.width = 1, len(points)
    m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    m.point_step, m.row_step, m.is_dense = 16, 16 * len(points), True
    m.data = np.asarray(points, np.float32).reshape(-1, 4).tobytes()
    return m


class Robot:
    """What a planner with the team interface publishes: three clouds per cycle (the connection points last), the
    roadmap's edges, and the robot's odometry."""

    def __init__(self, name, position, exploring, covered, connection, line):
        n = '/%s/planner/' % name
        self.pubs = [rospy.Publisher(n + t, PointCloud2, queue_size=2) for t in ('team_cells_exploring', 'team_cells_covered', 'team_cells_connection')]
        self.clouds = (exploring, covered, connection)
        self.edges = rospy.Publisher(n + 'keypose_graph_edge_marker_frame_raw', Marker, queue_size=2)
        self.odometry = rospy.Publisher('/%s/state_estimation_at_scan' % name, Odometry, queue_size=2)
        self.position, self.line = position, line
        self.got = {}
        self.subs = [rospy.Subscriber(n + t, Path, lambda m, k=t: self.got.__setitem__(k, m)) for t in ('team_route', 'team_not_mine')]

    def cycle(self):
        o = Odometry()
        o.header.stamp, o.pose.pose.orientation.w = rospy.Time.now(), 1.0
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = self.position
        self.odometry.publish(o)
        marker = Marker(type=Marker.LINE_LIST)
        for p, q in zip(self.line, self.line[1:]):
            marker.points += [Point(*p), Point(*q)]
        self.edges.publish(marker)
        for pub, points in zip(self.pubs, self.clouds):
            pub.publish(cloud(points))
            rospy.sleep(0.02)


class Server(unittest.TestCase):
    def test_server(self):
        rospy.init_node('test_muitare_server')
        c7, c8 = b((45.0, 2.0, 0.2)), b((22.0, 1.0, 0.2))
        p7, p8 = b((45.5, 0.3, 0.2)), b((22.5, 0.3, 0.2))
        a = Robot('robot1', (0.0, 0.0, 0.0), [(14.4, 0.0, 0.0, 101)], [(4.8, 0.0, 0.0, 100)], [(14.0, 0.0, 0.0, 101)],
                  [(float(x), 0.0, 0.0) for x in range(21)])
        r = Robot('robot2', b((48.0, 0.3, 0.2)), [c7 + (7,), c8 + (8,)], [], [p7 + (7,), p8 + (8,)],
                  [b((20.5 + i, 0.3, 0.2)) for i in range(30)])
        merge = rospy.Publisher('/robot1/muitare/merge', TransformStamped, queue_size=2)

        def run(seconds):
            end = rospy.get_time() + seconds
            while rospy.get_time() < end and not rospy.is_shutdown():
                a.cycle(); r.cycle()
                rospy.sleep(0.5)

        rospy.sleep(2.0)
        run(8)
        self.assertEqual((a.got, r.got), ({}, {}), 'a robot was told something before a merge')

        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'robot1', 'robot2'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = 30.0, 5.0, 0.2
        t.transform.rotation.z, t.transform.rotation.w = math.sin(0.25), math.cos(0.25)
        end = rospy.get_time() + 30
        while rospy.get_time() < end and not ('team_route' in a.got and 'team_route' in r.got and a.got['team_route'].poses):
            t.header.stamp = rospy.Time.now()
            merge.publish(t)
            run(1)
        run(3)

        def xyz(pose):
            return (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)

        route = a.got['team_route']
        self.assertEqual(route.header.frame_id, 'hold')
        cells = [xyz(p) for p in route.poses if p.pose.orientation.x > 0.5]
        self.assertEqual(len(cells), 2)                                                 # its own cell, then robot2's
        self.assertLess(math.dist(cells[0], (14.0, 0.0, 0.0)), 1e-3)
        self.assertLess(math.dist(cells[1], (22.5, 0.3, 0.2)), 1e-3)                    # the cell only robot2 has seen
        self.assertLess(math.dist(xyz(route.poses[-1]), (22.5, 0.3, 0.2)), 1e-3)
        on_the_way = [xyz(p) for p in route.poses if p.pose.orientation.x < 0.5]
        self.assertTrue(any(math.dist(p, (20.0, 0.0, 0.0)) < 1e-3 for p in on_the_way))  # to the end of its own roadmap
        self.assertTrue(any(math.dist(p, (20.5, 0.3, 0.2)) < 1e-3 for p in on_the_way))  # and over to robot2's
        self.assertEqual(a.got['team_not_mine'].poses, [])

        listed = [xyz(p) for p in r.got['team_not_mine'].poses]
        self.assertEqual(len(listed), 1)
        self.assertLess(math.dist(listed[0], c8), 1e-3)                                 # robot2 leaves that cell alone
        other = r.got['team_route']
        self.assertEqual(other.header.frame_id, 'hold')
        self.assertEqual(len([p for p in other.poses if p.pose.orientation.x > 0.5]), 1)
        self.assertLess(math.dist(xyz(other.poses[-1]), p7), 1e-3)                      # in robot2's own frame

        path = '/tmp/muitare_server.jsonl'
        self.assertTrue(os.path.exists(path) and time.time() - os.path.getmtime(path) < 30)
        last = json.loads(open(path).read().splitlines()[-1])
        self.assertEqual((last['members'], last['heard'], last['routes_found']), (['robot1', 'robot2'], ['robot1', 'robot2'], True))
        self.assertEqual((last['exploring'], last['targets'], last['unreachable'], last['join_edges_used']), (3, 3, 0, 1))
        self.assertEqual((last['cells'], last['solver_failures']), ({'robot1': 2, 'robot2': 1}, 0))


if __name__ == '__main__':
    rostest.rosrun('skid_muitare', 'test_server', Server, sys.argv)
