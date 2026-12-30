#!/usr/bin/env python3
"""MUI-TARE (re-implemented), the team's server for the planner after the merge (RA-L Sec. IV-C, Alg. 2, Eq. 4):
one node in the run, on the robot that carries the server.

In:  skid_muitare/AgentState of every robot of ~team (names: agent.state_topic; ~link relay = behind the link relay);
     ~merge (geometry_msgs/TransformStamped, the merge stage's output): header.frame_id = robot a,
     child_frame_id = robot b, transform = b's frame in a's (p_a = T p_b).
Out: once every ~period_s, for every robot that shares a sub-map with another and is heard, a skid_muitare/TeamPlan
     (names: agent.plan_topic). A robot that is in no sub-map is told nothing and plans alone.
The routing problem is solved by this package's minmax_vrp (or-tools). One line per sub-map and cycle in
<log_dir>/muitare_server.jsonl; what the lines hold: src/skid_muitare/team.py.
"""
import json
import math
import os

import roslib.packages
import rospy
from geometry_msgs.msg import Point32, TransformStamped

from skid_muitare import agent, solver
from skid_muitare import team as team_lib
from skid_muitare.msg import AgentState, TeamPlan


def matrix(transform):
    q, t = transform.rotation, transform.translation
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) or 1.0
    x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z],
            [0.0, 0.0, 0.0, 1.0]]


class Node:
    def __init__(self):
        robots = [r for r in str(rospy.get_param('~team')).split(',') if r]
        server, link = rospy.get_param('~server'), rospy.get_param('~link')
        if len(robots) < 2 or server not in robots or link not in ('relay', 'ideal'):
            raise SystemExit('muitare_server: ~team needs two robots at least, ~server one of them, ~link relay or ideal')
        states = [agent.state_topic(r, server, link, True) for r in robots]
        plans = [agent.plan_topic(r, server, link, True) for r in robots]
        self.hold_s = float(rospy.get_param('~hold_s', 10.0))
        program = rospy.get_param('~solver', '') or (roslib.packages.find_node('skid_muitare', 'minmax_vrp') or [''])[0]
        if not program or not os.path.exists(program):
            raise SystemExit('muitare_server: the routing program minmax_vrp of skid_muitare is not built')
        self.vrp = solver.MinMaxVrp(program, int(rospy.get_param('~solver_limit_ms', solver.LIMIT_MS)))
        self.team = team_lib.Team(robots, self.vrp.solve, self.hold_s)
        log_dir = rospy.get_param('~log_dir', '')
        self.log = open(os.path.join(log_dir, 'muitare_server.jsonl'), 'a', buffering=1) if log_dir else None
        self.pubs = {r: rospy.Publisher(name, TeamPlan, queue_size=2) for r, name in zip(robots, plans)}
        for r, name in zip(robots, states):
            rospy.Subscriber(name, AgentState, self.on_state, callback_args=r, queue_size=2)
        rospy.Subscriber('~merge', TransformStamped, self.on_merge, queue_size=10)
        rospy.on_shutdown(self.vrp.close)
        rospy.Timer(rospy.Duration(float(rospy.get_param('~period_s', 1.0))), self.on_timer)
        rospy.loginfo('muitare_server: team %s, hold %.1f s, routing limit %d ms' % (','.join(robots), self.hold_s, self.vrp.limit_ms))

    def on_state(self, msg, robot):
        if msg.robot != robot:
            return
        cells = {}
        for index, status, centre, point in zip(msg.cell_index, msg.cell_status, msg.cell_centre, msg.cell_connection):
            cells[index] = ((centre.x, centre.y, centre.z), None if math.isnan(point.x) else (point.x, point.y, point.z), status)
        roadmap = None
        if msg.has_roadmap:
            roadmap = ([(p.x, p.y, p.z) for p in msg.roadmap_node], list(zip(msg.roadmap_edge[0::2], msg.roadmap_edge[1::2])))
        # the time this server heard it, not the time it was written: a state that waited on the link is not fresh news
        # of where the robot is, but the robot is heard
        self.team.state(robot, rospy.get_time(), (msg.position.x, msg.position.y, msg.position.z), cells, msg.cell_size,
                        msg.cell_height, roadmap, [(b.x, b.y, b.z) for b in msg.blocked])

    def on_merge(self, msg):
        self.team.merge(msg.header.frame_id, msg.child_frame_id, matrix(msg.transform))

    def on_timer(self, _event):
        now = rospy.get_time()
        told, records = self.team.step(now)
        for robot, entry in told.items():
            plan = TeamPlan()
            plan.header.stamp = rospy.Time.from_sec(now)
            plan.robot = robot
            plan.hold = entry['hold']
            plan.route = [Point32(*p) for p, _ in entry['route']]
            plan.route_is_cell = [c for _, c in entry['route']]
            plan.route_cell_centre = [Point32(*c) for c in entry['cell_centres']]
            plan.not_mine = [Point32(*p) for p in entry['not_mine']]
            self.pubs[robot].publish(plan)
        if self.log:
            for record in records:
                record['solver_failures'] = self.vrp.failures
                self.log.write(json.dumps(record) + '\n')


if __name__ == '__main__':
    rospy.init_node('muitare_server')
    Node()
    rospy.spin()
