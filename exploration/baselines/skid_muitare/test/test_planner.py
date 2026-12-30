#!/usr/bin/env python3
"""planner.test: one robot's TARE with the team interface (tare_team) and its helper, as muitare.launch starts them,
on stand-in inputs (standing in a 30 m room); this test plays the team's server.
- Told nothing, the planner gives waypoints as TARE without a team does, and the helper sends its cells up every cycle.
- The exploring cells around the robot that have viewpoints are told as "local" (the server routes nobody there).
- A route through a cell the robot has never seen becomes the planner's global path.
- A route to a cell around the robot (a plan one cycle old) does not stop the local planner: it goes on selecting
  viewpoints there. The stand-in robot does not move: how it drives then is not seen here.
- Cells listed as a teammate's are left by the local planner while they are listed; with "hold" the robot does not
  end its exploration.
- While the merge stage drives the robot (ActiveMerge), the server's waypoint goes to the robot in the place of
  TARE's, which keeps planning; released, or the server not heard for team_hold_s, TARE's waypoint goes out again.
- The server falls silent: after team_hold_s the cells are the robot's again (nothing was marked for good).
- Not in the paper: while a route is in force, a new disc of the navigation's adapter on the planner's no-go topic
  makes the helper tell the route's first cell as blocked, in every state from then on, and write the act with what
  stood beside it; the adapter's state UNREACHABLE with a goal in that disc blocks no further cell while the planner's
  own waypoint lies elsewhere.
- Everything listed and no hold: the planner ends its exploration, as upstream does when it has nothing left."""
import json
import math
import os
import sys
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from skid_muitare.msg import ActiveMerge, AgentState, TeamPlan

P = '/robot2/sensor_coverage_planner/'
HOLD_S = 4.0


class Planner(unittest.TestCase):
    def test_planner(self):
        rospy.init_node('test_muitare_planner')
        got = {}
        subs = [rospy.Subscriber(name, kind, lambda m, k=key: got.__setitem__(k, m)) for key, name, kind in (
            ('state', '/robot2/skid/out/muitare_state_to_robot1', AgentState),
            ('global', P + 'global_path_frame_raw', Path),
            ('selected', P + 'selected_viewpoint_vis_cloud_frame_raw', PointCloud2),
            ('finish', P + 'exploration_finish', Bool),
            ('waypoint', '/robot2/way_point_raw_frame_raw', PointStamped))]
        plan_pub = rospy.Publisher('/robot1/skid/out/muitare_plan_to_robot2', TeamPlan, queue_size=2)
        out, own_waypoints = [], []
        subs.append(rospy.Subscriber('/robot2/way_point_raw_frame_raw', PointStamped, lambda m: out.append((rospy.get_time(), m))))
        subs.append(rospy.Subscriber('/robot2/muitare/explore_way_point', PointStamped, lambda m: own_waypoints.append(rospy.get_time())))
        relayed = []      # after the environment's frame relay (its own line, skid_tare's waypoint_relay.launch)
        subs.append(rospy.Subscriber('/robot2/way_point_raw', PointStamped, lambda m: relayed.append((rospy.get_time(), m))))
        active_pub = rospy.Publisher('/robot1/skid/out/muitare_active_to_robot2', ActiveMerge, queue_size=2)

        def drive(seconds, active):
            end = rospy.get_time() + seconds
            while rospy.get_time() < end and not rospy.is_shutdown():
                word = ActiveMerge(robot='robot2', active=active, state='BACK_TO_OVERLAP' if active else '')
                word.header.stamp, word.waypoint = rospy.Time.now(), Point32(12.5, -3.0, 0.7)
                active_pub.publish(word)
                rospy.sleep(0.5)

        def servers(since):
            return [(round(m.point.x, 2), round(m.point.y, 2), round(m.point.z, 2)) == (12.5, -3.0, 0.7) for t, m in out if t >= since]

        def run(seconds, plan=None):
            end = rospy.get_time() + seconds
            while rospy.get_time() < end and not rospy.is_shutdown():
                if plan is not None:
                    plan.header.stamp = rospy.Time.now()
                    plan_pub.publish(plan)
                rospy.sleep(0.5)

        def selected():
            return got['selected'].width * got['selected'].height

        def exploring():
            return [i for i, s in zip(got['state'].cell_index, bytearray(got['state'].cell_status)) if s in (1, 3)]

        def local():
            return [i for i, s in zip(got['state'].cell_index, bytearray(got['state'].cell_status)) if s == 3]

        def finished():
            return 'finish' in got and got['finish'].data

        # told nothing
        end = rospy.get_time() + 90
        while rospy.get_time() < end and not all(k in got for k in ('state', 'global', 'selected', 'waypoint')):
            rospy.sleep(0.5)
        run(6)
        state = got['state']
        self.assertEqual((state.robot, round(state.cell_size, 2), state.cell_height), ('robot2', 9.6, 3.0))
        own = exploring()
        self.assertGreaterEqual(len(own), 1, 'the planner holds no exploring cell')
        alone = selected()
        self.assertGreater(alone, 2, 'the local planner selected no viewpoint')
        w = got['waypoint']
        self.assertEqual(w.header.frame_id, 'map')
        self.assertLess(max(abs(w.point.x), abs(w.point.y)), 16.0)
        self.assertTrue(relayed, 'the frame relay passed none of TARE\'s waypoints on')
        self.assertEqual(relayed[-1][1].header.frame_id, 'robot2/map')
        self.assertFalse(finished())
        mine = local()
        self.assertGreaterEqual(len(mine), 1, 'no cell around the robot is told as the local planner\'s')
        print('cells: %d exploring, of them %d local; %d viewpoints selected' % (len(own), len(mine), alone))

        # the merge stage drives the robot: the server's waypoint in the place of TARE's
        self.assertTrue(out and not any(servers(0.0)))
        start = rospy.get_time()
        drive(5.0, True)
        told = servers(start + 1.5)
        self.assertTrue(told and all(told), 'TARE\'s waypoint reached the robot while ActiveMerge drove it')
        self.assertEqual(out[-1][1].header.frame_id, 'map')            # the frame TARE's waypoints carry
        through = [m for t, m in relayed if t >= start + 1.5]       # the server's waypoint passes the frame relay too
        self.assertTrue(through and all((round(m.point.x, 2), round(m.point.y, 2)) == (12.5, -3.0) for m in through),
                        'the frame relay did not pass the server\'s waypoint on')
        self.assertTrue([t for t in own_waypoints if t >= start + 1.5], 'TARE stopped planning while the robot was driven')
        start = rospy.get_time()
        drive(3.0, False)                                              # released
        back = servers(start + 1.5)
        self.assertTrue(back and not any(back), 'TARE\'s waypoint did not come back after the release')
        drive(2.0, True)                                               # driven again, then the server is not heard
        start = rospy.get_time()
        run(HOLD_S + 3.0)
        late = servers(start + HOLD_S + 1.5)
        self.assertTrue(late and not any(late), 'the robot was not given back to TARE after team_hold_s without the server')
        self.assertFalse(finished())

        # a route through a cell the robot has never seen
        z = state.position.z
        run(6, TeamPlan(robot='robot2', hold=True, route=[Point32(5.0, 0.0, z), Point32(40.0, 3.0, z), Point32(60.0, 0.0, z)],
                        route_is_cell=[False, False, True]))
        path = [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in got['global'].poses]
        for point in ((5.0, 0.0), (40.0, 3.0), (60.0, 0.0)):
            self.assertIn(point, path)
        self.assertLess(path.index((5.0, 0.0)), path.index((40.0, 3.0)))
        self.assertLess(path.index((40.0, 3.0)), path.index((60.0, 0.0)))

        # the navigation gives up on a goal while that route is in force (not in the paper)
        nogo_pub = rospy.Publisher(P + 'nogo_boundary', PolygonStamped, queue_size=1, latch=True)
        status_pub = rospy.Publisher('/robot2/planner_adapter/status', String, queue_size=2, latch=True)
        route = TeamPlan(robot='robot2', hold=True, route=[Point32(5.0, 0.0, z), Point32(40.0, 3.0, z), Point32(60.0, 0.0, z)],
                         route_is_cell=[False, False, True], route_cell_centre=[Point32(62.4, 0.0, z)])
        run(2, route)
        self.assertEqual(len(got['state'].blocked), 0)
        disc = PolygonStamped()                           # one disc as the adapter writes it, away from the room
        disc.header.frame_id = 'map'
        disc.polygon.points = [Point32(40.0 + 1.553 * math.cos(math.pi * k / 6.0), 40.0 + 1.553 * math.sin(math.pi * k / 6.0), 0.0) for k in range(12)]
        nogo_pub.publish(disc)
        run(3, route)
        self.assertEqual([(round(q.x, 2), round(q.y, 2)) for q in got['state'].blocked], [(62.4, 0.0)])
        nogo_pub.publish(disc)                            # the same disc again is no new act
        route.route_cell_centre = [Point32(62.4, 9.6, z)]
        status_pub.publish(String(data=json.dumps({'state': 'UNREACHABLE', 'goal_id': 7, 'reason': 'no_valid_goal', 'goal': [40.3, 40.2, 0.3]})))
        run(4, route)                                     # TARE's own waypoint is in the room, not in the disc
        self.assertEqual(len(got['state'].blocked), 1)
        status_pub.publish(String(data=json.dumps({'state': 'FOLLOWING', 'goal_id': 8, 'reason': '', 'goal': [3.0, 0.0, 0.3]})))

        # a route to a cell around the robot
        state = got['state']
        k = list(state.cell_index).index(local()[0])
        at = state.cell_connection[k] if state.cell_connection[k].x == state.cell_connection[k].x else state.cell_centre[k]
        run(6, TeamPlan(robot='robot2', hold=True, route=[Point32(at.x, at.y, at.z)], route_is_cell=[True]))
        self.assertGreater(selected(), 2, 'a route to a cell around the robot stopped the local planner')
        self.assertFalse(finished())
        w = got['waypoint']
        self.assertLess(max(abs(w.point.x), abs(w.point.y)), 16.0)

        # every cell around the robot is a teammate's, and the team has cells left
        c = state.cell_centre[0]
        block = [Point32(c.x + dx * state.cell_size, c.y + dy * state.cell_size, c.z + dz * state.cell_height)
                 for dx in range(-6, 7) for dy in range(-6, 7) for dz in range(-2, 3)]
        run(2, TeamPlan(robot='robot2', hold=True, not_mine=block))
        listed = exploring()
        run(8, TeamPlan(robot='robot2', hold=True, not_mine=block))
        self.assertLessEqual(selected(), 2, 'the local planner still selects viewpoints in cells that are a teammate\'s')
        self.assertNotIn((60.0, 0.0), [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in got['global'].poses])
        self.assertEqual(exploring(), listed)              # what the robot tells of its own cells stands while listed
        self.assertGreaterEqual(len(listed), 1)
        self.assertFalse(finished(), 'the robot ended its exploration while the team has cells left')

        # the server falls silent
        run(HOLD_S + 6.0)
        self.assertGreater(selected(), 2, 'the cells did not come back after the server fell silent')
        self.assertGreaterEqual(len(exploring()), 1, 'the cells were marked covered for good')
        self.assertFalse(finished())

        # everything is a teammate's and the team has nothing left
        end = rospy.get_time() + 30
        while rospy.get_time() < end and not finished():
            run(1, TeamPlan(robot='robot2', hold=False, not_mine=block))
        self.assertTrue(finished(), 'with nothing left the planner did not end its exploration')
        del subs

        path = '/tmp/robot2_muitare_agent.jsonl'
        self.assertTrue(os.path.exists(path) and time.time() - os.path.getmtime(path) < 60)
        lines = [json.loads(line) for line in open(path).read().splitlines()[-400:]]
        drives = [(e['on'], e['why']) for e in lines if e.get('event') == 'active_merge'][-4:]
        self.assertEqual(drives, [(True, 'BACK_TO_OVERLAP'), (False, 'released'), (True, 'BACK_TO_OVERLAP'), (False, 'server not heard')])
        last = lines[-1]
        self.assertEqual((last['cells'], last['not_mine'], last['hold']), (0, len(block), False))
        acts = [e for e in lines if e.get('event') in ('disc', 'goal_in_disc')]
        self.assertEqual([(e['event'], e['new'], e['why_not'], e['cell_blocked'][:2], [round(v) for v in e['disc'][:2]]) for e in acts[-1:]],
                         [('disc', True, '', [62.4, 0.0], [40, 40])])
        for key in ('pos', 'first_cell', 'route_head', 'waypoint', 'lookahead', 'nav', 'discs', 'blocked', 'nav_goal_in_disc'):
            self.assertIn(key, acts[-1])
            self.assertIn(key, last)
        self.assertEqual((last['discs'], last['blocked'], last['nav']['state']), (1, 1, 'FOLLOWING'))
        path = '/tmp/robot2_lookahead.jsonl'          # the recorder shared with TARE and M-TARE got this planner's three topics
        self.assertTrue(os.path.exists(path) and time.time() - os.path.getmtime(path) < 120)
        mine = [json.loads(line) for line in open(path).read().splitlines()[-40:] if '"muitare"' in line]
        self.assertGreater(len(mine), 5, 'the lookahead record has no lines of this planner')


if __name__ == '__main__':
    rostest.rosrun('skid_muitare', 'test_planner', Planner, sys.argv)
