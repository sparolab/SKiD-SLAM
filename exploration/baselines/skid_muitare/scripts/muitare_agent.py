#!/usr/bin/env python3
"""MUI-TARE (re-implemented), a robot's side of the planner after the merge: one node per ground robot of the team.

Up: what this robot's own TARE (package tare_team) holds, in the robot's own frame, as one skid_muitare/AgentState per
  planning cycle: its exploring and covered cells, for the exploring ones their point on the roadmap, the robot's
  position, and every ~roadmap_period_s the roadmap itself (from TARE's edge marker).
Down: a skid_muitare/TeamPlan of the team's server becomes TARE's two team inputs: team_route (nav_msgs/Path, each
  pose a point in the own frame, orientation.x = 1 for a cell to visit; frame_id "hold" = do not go home yet) and
  team_not_mine (the centres of the own cells that are a teammate's).
Waypoint: TARE's waypoint (~explore_waypoint) goes on to the robot's waypoint chain (~waypoint) unchanged, except
  while the merge stage drives the robot (skid_muitare/ActiveMerge on ~active, active and heard within
  ~hold_s): then the server's waypoint goes out in its place, and TARE's is dropped. TARE keeps planning meanwhile.
Of the route the node keeps nothing: when the server falls silent, TARE itself drops route and list after its
team_hold_s and plans alone, as upstream does.

Not in the paper (safety fix of ours, ~block_cells, SKID_BASELINE_TEAM_CELL_BLOCK): a cell of a route that the
  robot's own navigation gives up on. The verdict is the navigation's, not this node's, in the environment's two
  words: (1) each new disc its adapter adds to TARE's no-go areas (~nogo; SKID_ART_TARE_BLOCK), (2) its state
  UNREACHABLE (~nav_status) with a goal inside a disc that is already there, for which the adapter adds no disc.
  Either one, while a route of the server is in force, names the first cell of that route. The node keeps those
  cells (the centres of their subspaces) for the rest of the run and sends the list with every state; the server
  leaves them off this robot's routes (skid_muitare.agent.Blocked has the conditions). A robot whose navigation
  gives no such verdict (the Scout's local planner) never blocks a cell.

Records in <log_dir>/<robot>_muitare_agent.jsonl: one line per plan (with the route's first cell and first points,
TARE's waypoint and lookahead point, the navigation's state and goal, the number of discs and of blocked cells), one
per start and end of an ActiveMerge drive, one per new disc (event "disc": the same fields, whether a cell was
blocked, and if not why) and one per cell blocked for a goal inside an old disc (event "goal_in_disc").
"""
import json
import math
import os

import rospy
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from skid_muitare import agent
from skid_muitare.msg import ActiveMerge, AgentState, TeamPlan


def points(cloud):
    return list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z', 'intensity'), skip_nans=True))


class Node:
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        planner = rospy.get_param('~planner')                      # the planner node's name: its parameters are read
        self.roadmap_period = float(rospy.get_param('~roadmap_period_s', 5.0))
        while not rospy.is_shutdown() and not rospy.has_param(planner + '/kGridWorldCellHeight'):
            rospy.loginfo_throttle(10.0, 'muitare_agent: waiting for the parameters of %s' % planner)
            rospy.sleep(0.2)
        self.cell_size = rospy.get_param(planner + '/viewpoint_manager/number_x') * rospy.get_param(planner + '/viewpoint_manager/resolution_x') / 5.0
        self.cell_height = float(rospy.get_param(planner + '/kGridWorldCellHeight'))
        log_dir = rospy.get_param('~log_dir', '')
        self.log = open(os.path.join(log_dir, '%s_muitare_agent.jsonl' % self.robot), 'a', buffering=1) if log_dir else None
        self.position = None
        self.exploring, self.covered, self.local, self.edges = [], [], [], None
        self.roadmap_sent = None
        self.sent = self.plans = 0
        self.state_pub = rospy.Publisher('~state', AgentState, queue_size=2)
        self.route_pub = rospy.Publisher('~team_route', Path, queue_size=1)
        self.list_pub = rospy.Publisher('~team_not_mine', Path, queue_size=1)
        rospy.Subscriber('~odometry', Odometry, self.on_odometry, queue_size=5)
        rospy.Subscriber('~cells_exploring', PointCloud2, lambda m: setattr(self, 'exploring', points(m)), queue_size=1)
        rospy.Subscriber('~cells_covered', PointCloud2, lambda m: setattr(self, 'covered', points(m)), queue_size=1)
        rospy.Subscriber('~cells_local', PointCloud2, lambda m: setattr(self, 'local', points(m)), queue_size=1)
        rospy.Subscriber('~roadmap_edges', Marker, lambda m: setattr(self, 'edges', [(p.x, p.y, p.z) for p in m.points]), queue_size=1)
        # the planner publishes the four clouds in this order, the connection points last: one state per cycle
        rospy.Subscriber('~cells_connection', PointCloud2, self.on_cycle, queue_size=1)
        rospy.Subscriber('~plan', TeamPlan, self.on_plan, queue_size=2)
        self.hold_s = float(rospy.get_param('~hold_s', rospy.get_param(planner + '/team_hold_s', 10.0)))
        self.driven_until, self.drive_state, self.frame, self.drives = None, '', 'map', 0
        self.waypoint_pub = rospy.Publisher('~waypoint', PointStamped, queue_size=5)
        rospy.Subscriber('~explore_waypoint', PointStamped, self.on_explore_waypoint, queue_size=5)
        rospy.Subscriber('~active', ActiveMerge, self.on_active, queue_size=2)
        # a cell the navigation gives up on (not in the paper): on by default; false: the cell
        # stays on this robot's route
        self.verdicts = agent.Blocked(self.cell_size, self.cell_height, self.hold_s, bool(rospy.get_param('~block_cells', True)))
        self.route_head, self.lookahead, self.nav = [], None, {}
        rospy.Subscriber('~nogo', PolygonStamped, self.on_nogo, queue_size=2)
        rospy.Subscriber('~nav_status', String, self.on_nav_status, queue_size=2)
        rospy.Subscriber('~lookahead', PointCloud2, self.on_lookahead, queue_size=1)
        rospy.loginfo('muitare_agent %s: cells %.2f x %.2f x %.2f m, roadmap every %.1f s, cells the navigation gives up on are %s'
                      % (self.robot, self.cell_size, self.cell_size, self.cell_height, self.roadmap_period,
                         'blocked for this robot' if self.verdicts.on else 'left on the route'))

    def on_odometry(self, msg):
        p = msg.pose.pose.position
        self.position = (p.x, p.y, p.z)

    def on_cycle(self, connection):
        if self.position is None:
            return
        now = rospy.get_time()
        msg = AgentState()
        msg.header.stamp = rospy.Time.from_sec(now)
        msg.robot = self.robot
        msg.position = Point32(*self.position)
        msg.cell_size, msg.cell_height = self.cell_size, self.cell_height
        held = sorted(agent.cells(self.exploring, self.covered, points(connection), self.local).items())
        msg.cell_index = [index for index, _ in held]
        msg.cell_status = bytes(status for _, (_, _, status) in held)             # uint8[] is bytes in rospy
        msg.cell_centre = [Point32(*centre) for _, (centre, _, _) in held]
        msg.cell_connection = [Point32(*(point if point is not None else agent.nan_point())) for _, (_, point, _) in held]
        if self.edges is not None and (self.roadmap_sent is None or now - self.roadmap_sent >= self.roadmap_period):
            nodes, edges = agent.roadmap(self.edges)
            msg.has_roadmap = True
            msg.roadmap_node = [Point32(*n) for n in nodes]
            msg.roadmap_edge = [i for e in edges for i in e]
            self.roadmap_sent = now
        msg.blocked = [Point32(*b) for b in list(self.verdicts.cells)]
        self.state_pub.publish(msg)
        self.sent += 1

    def driven(self, now):
        return self.driven_until is not None and now <= self.driven_until

    def on_nav_status(self, msg):
        try:
            status = json.loads(msg.data)
            goal = status.get('goal')
            self.nav = {'state': status.get('state'), 'goal_id': status.get('goal_id'), 'reason': status.get('reason'),
                        'goal': None if not goal else [round(float(v), 2) for v in goal[:2]]}
        except (ValueError, TypeError, AttributeError):
            return
        now = rospy.get_time()
        self.told(now, self.verdicts.status(now, self.nav['state'], self.nav['goal'], self.driven(now)))

    def on_nogo(self, msg):
        now = rospy.get_time()
        for record in self.verdicts.nogo(now, [(p.x, p.y, p.z) for p in msg.polygon.points], self.driven(now)):
            self.told(now, record)

    def told(self, now, record):
        """A verdict of the navigation and what followed from it: one line on the screen and in the record."""
        if record is None:
            return
        cell = record['cell_blocked']
        rospy.logwarn('muitare_agent %s: the navigation gave up on a goal (%s, disc at %.1f, %.1f): %s'
                      % (self.robot, 'a new disc' if record['event'] == 'disc' else 'UNREACHABLE inside an old disc',
                         record['disc'][0], record['disc'][1],
                         record['why_not'] or ('the route\'s first cell at %.1f, %.1f, %.1f is blocked for this robot%s'
                                               % (cell[0], cell[1], cell[2], '' if record['new'] else ' already'))))
        if self.log:
            line = {'t': round(now, 3)}
            line.update(record)
            line.update(self.beside())
            self.log.write(json.dumps(line) + '\n')

    def on_lookahead(self, cloud):
        for p in point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True):
            self.lookahead = (p[0], p[1], p[2])
            break

    def beside(self):
        """What the planner and the navigation hold now, for the records."""
        def r(p, n=3):
            return None if p is None else [round(v, 2) for v in p[:n]]
        v = self.verdicts
        return {'pos': r(self.position), 'first_cell': r(v.cell), 'route_head': [r(p) for p in self.route_head],
                'waypoint': r(v.waypoint, 2), 'waypoints_on_cell': v.waypoints, 'lookahead': r(self.lookahead, 2),
                'nav': dict(self.nav), 'nav_goal_in_disc': agent.inside(v.goal, v.discs),
                'waypoint_in_disc': agent.inside(v.waypoint, v.discs), 'discs': len(v.discs), 'blocked': len(v.cells)}

    def on_explore_waypoint(self, msg):
        self.frame = msg.header.frame_id or self.frame
        self.verdicts.on_waypoint((msg.point.x, msg.point.y))
        now = rospy.get_time()
        if self.driven_until is not None and not self.driven(now):
            self.drive(False, now, 'server not heard')
        if not self.driven(now):
            self.waypoint_pub.publish(msg)

    def on_active(self, word):
        if word.robot != self.robot:
            return
        now = rospy.get_time()
        if not word.active:
            if self.driven_until is not None:
                self.drive(False, now, 'released')
            return
        if self.driven_until is None:
            self.drive(True, now, word.state)
        self.driven_until, self.drive_state = now + self.hold_s, word.state
        out = PointStamped()
        out.header.stamp, out.header.frame_id = rospy.Time.from_sec(now), self.frame
        out.point.x, out.point.y, out.point.z = word.waypoint.x, word.waypoint.y, word.waypoint.z
        self.waypoint_pub.publish(out)

    def drive(self, on, now, why):
        self.driven_until = now + self.hold_s if on else None
        self.drives += on
        rospy.loginfo('muitare_agent %s: ActiveMerge %s (%s)' % (self.robot, 'drives the robot' if on else 'ended', why))
        if self.log:
            self.log.write(json.dumps({'t': round(now, 3), 'event': 'active_merge', 'on': bool(on), 'why': why, 'drives': self.drives}) + '\n')

    def on_plan(self, plan):
        if plan.robot != self.robot:
            return
        stamp = rospy.Time.now()
        route = Path()
        route.header.stamp = stamp
        route.header.frame_id = 'hold' if plan.hold else ''
        for p, is_cell in zip(plan.route, plan.route_is_cell):
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p.x, p.y, p.z
            pose.pose.orientation.x = 1.0 if is_cell else 0.0
            pose.pose.orientation.w = 0.0 if is_cell else 1.0
            route.poses.append(pose)
        listed = Path()
        listed.header.stamp = stamp
        for p in plan.not_mine:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p.x, p.y, p.z
            pose.pose.orientation.w = 1.0
            listed.poses.append(pose)
        self.list_pub.publish(listed)
        self.route_pub.publish(route)
        self.plans += 1
        self.verdicts.plan(stamp.to_sec(), agent.first_cell(plan.route_is_cell, [(c.x, c.y, c.z) for c in plan.route_cell_centre]))
        self.route_head = [(p.x, p.y, p.z) for p in plan.route[:2]]
        if self.log:
            age = stamp.to_sec() - plan.header.stamp.to_sec()
            record = {'t': round(stamp.to_sec(), 3), 'plan_age_s': round(age, 3) if math.isfinite(age) else None,
                      'cells': sum(plan.route_is_cell), 'route_points': len(plan.route),
                      'not_mine': len(plan.not_mine), 'hold': plan.hold, 'states_sent': self.sent}
            record.update(self.beside())
            self.log.write(json.dumps(record) + '\n')


if __name__ == '__main__':
    rospy.init_node('muitare_agent')
    Node()
    rospy.spin()
