#!/usr/bin/env python3
"""ROS 2 (Jazzy): sends a robot that does not explore to the unseen sides of the rocks another robot (the rover) registers.
allocate.py holds the decisions, goto.py walks; one instance per inspecting robot, no server.

In this robot's namespace: odom, `skid_odom` (the odometry the map fusion reads), rock_map (this robot's own), goto_status.
From the rover (`rover`: its namespace): rock_map, odom, `skid_odom`. From the map fusion: /<fusion>/<topic>/trans_map of this
robot and the rover. With the other inspecting robots (`mates`: namespaces, comma-separated): rock_state (JSON, see
allocate.Auction.message), sent on every change and every second.
-> goal, track (where the rover has driven, latched) and mates (JSON: where the other inspecting robots are and the next metres they
are about to walk, for goto.py), all in this robot's odom frame.

Frames: every robot plans in its own level world frame W (odom); the fusion works between the odometry frames S (skid_odom) and the
team's frame M = the rover's S. W<-S is odom x skid_odom^-1 of the same stamp, so loop closures in S are followed. Bids, claims and
rock_state are in the rover's W. base_in_est: position of odom's body in skid_odom's body [m] (0 where they are the same).
M<-S comes from team_graph.py (/team_graph) once it has this robot, before that from trans_map. The team graph corrects every
keyframe by itself: rocks, the rover's track and this robot's own rocks move with the nearest keyframe of the robot that mapped them,
the way to a goal with this robot's last one.
mission_s [s] (0: open end): length of the mission, counted from the rover's first metre; view points that can be reached and
looked at before its end come first (parameter late: what a robot does without one).
Nothing happens before the first M<-S of this robot has held still for `fusion_wait` s; after a jump of more than 1 m the old one
is used until the new one holds still; smaller corrections move the goal.
first_walk [m] (0: off): walk this far straight ahead before that. A robot that stands gives the fusion one keyframe only, which
was matched with the rover in 1 of 4 recorded cases, the next one (2 m on) in 4 of 4. Not fused walk_again_s after that walk: it
walks as far to its left, at most `walks` times (round a square, so it stays near its start and looks another way each time); a
refused walk turns left again at once."""
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from allocate import DEFAULTS, Auction, Track, move, move_rocks, planar  # noqa: E402
from team_graph import inv  # noqa: E402


def pose_matrix(x, y, z, qx, qy, qz, qw):
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    T[:3, 3] = x, y, z
    return T


def matrix(m):
    """Pose of an Odometry message as 4x4."""
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return pose_matrix(p.x, p.y, p.z, q.x, q.y, q.z, q.w)


class Frames:
    """M <- S of two robots: one transform each (map fusion), or one per keyframe (team graph)."""

    def __init__(self, me, rover, source):
        """me, rover: (n, 4, 4) corrections, and (n, 3) keyframe positions in S (None: n = 1)."""
        self.me, self.rover, self.source = me, rover, source

    @staticmethod
    def of_team(d, me, rover):
        """From a team_graph message, or None when one of the two is not in it."""
        out = []
        for name in (me, rover):
            r = d['robots'].get(name)
            if r is None:
                return None
            C = np.array([pose_matrix(*c[1:8]) for c in r['corrections']])
            out.append((C, (inv(C) @ np.c_[np.array([t[1:4] for t in r['track']]), np.ones(len(C))][..., None])[:, :3, 0]))
        return Frames(*out, 'team graph')

    def nearest(self, robot, p):
        """M <- S of `robot` at the point p of its S."""
        C, at = robot
        return C[0] if at is None else C[int(np.hypot(*(at - p[:3])[:, :2].T).argmin())]

    def rover_to_me(self, W_S, x, y):
        """(x, y, yaw) of the rover's W in this robot's W, as it holds at (x, y) of the rover's W."""
        W_me, W_rover = W_S
        p = inv(W_rover) @ [x, y, 0.0, 1.0]
        return planar(W_me @ inv(self.me[0][-1]) @ self.nearest(self.rover, p) @ inv(W_rover))

    def me_to_rover(self, W_S, x, y, now=True):
        """The other way at (x, y) of this robot's W; now: with its last correction, else with that of the nearest keyframe."""
        W_me, W_rover = W_S
        C = self.me[0][-1] if now else self.nearest(self.me, inv(W_me) @ [x, y, 0.0, 1.0])
        q = C @ inv(W_me) @ [x, y, 0.0, 1.0]
        K, at = self.rover
        k = 0 if at is None else int(np.hypot(*((K @ np.c_[at, np.ones(len(K))][..., None])[:, :2, 0] - q[:2]).T).argmin())
        return planar(W_rover @ inv(K[k]) @ C @ inv(W_me))


class Robot:
    """Path of a robot in its W, and W <- S from odom and skid_odom of the same stamp."""

    def __init__(self, base_in_est):
        self.base = np.eye(4)
        self.base[:3, 3] = base_in_est
        self.recent, self.W_S, self.pose, self.yaw, self.path, self.been = ({}, {}), None, None, 0.0, [], []

    def on(self, which, m):
        ns = Time.from_msg(m.header.stamp).nanoseconds
        mine, other = self.recent[which], self.recent[1 - which]
        mine[ns] = matrix(m)
        if len(mine) > 200:
            del mine[min(mine)]
        near = min(other, key=lambda k: abs(k - ns), default=None)
        if near is not None and abs(near - ns) <= 5_000_000:
            W, S = (mine[ns], other[near]) if which == 0 else (other[near], mine[ns])
            self.W_S = W @ np.linalg.inv(S @ self.base)
        if which == 0:
            self.add(ns * 1e-9, mine[ns])

    def add(self, t, T):
        x, y = float(T[0, 3]), float(T[1, 3])
        self.pose, self.yaw = (x, y), planar(T)[2]
        if not self.path or math.dist(self.path[-1], (x, y)) > 0.5:
            self.path.append((x, y))
        if not self.been or math.dist(self.been[-1][:2], (x, y)) > 1.0:
            self.been.append([x, y, t, t])
        self.been[-1][3] = t


class RockAlloc(Node):
    def __init__(self):
        super().__init__('rock_alloc')
        gp = lambda n, d: self.declare_parameter(n, d).value
        P = {k: gp(k, v) for k, v in DEFAULTS.items()}
        rover, topic, skid = gp('rover', '/rover_explore').rstrip('/'), gp('fusion_topic', 'context'), gp('skid_odom', 'solid/odometry')
        me = gp('fusion', 'robot1')
        self.wait, self.file, self.first_walk = gp('fusion_wait', 5.0), gp('log', ''), gp('first_walk', 0.0)
        self.mission = gp('mission_s', 0.0)
        self.again, self.walks, self.walked, self.turns, self.rest = gp('walk_again_s', 25.0), gp('walks', 5), 0, 0, None
        if self.file:
            open(self.file, 'w').close()
        self.A = Auction(me, self.log, **P)
        self.robot, self.rover = Robot(gp('base_in_est', [0.0, 0.0, 0.0])), Robot(gp('rover_base_in_est', [0.0, 0.0, 0.0]))
        self.M = {'me': None, 'rover': np.eye(4)}          # M <- S from the map fusion; the rover's odometry anchors the map
        self.names, self.team = (me, gp('rover_fusion', 'robot0')), None
        self.latest, self.frames, self.steady, self.was = None, None, 0.0, None      # Frames: the newest, the one in use, since when
        self.frame = ''
        self.rover_rocks, self.own_rocks, self.sent, self.sent_t, self.drawn = [], [], None, 0.0, None
        self.last, self.beat, self.note, self.heard = None, -1e9, -1e9, False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal = self.create_publisher(PoseStamped, 'goal', 1)
        self.track = self.create_publisher(Path, 'track', latched)
        self.state = self.create_publisher(String, 'rock_state', 10)
        self.mates, self.ahead = self.create_publisher(String, 'mates', 1), []
        for r, ns in ((self.robot, ''), (self.rover, rover + '/')):
            for k, name in enumerate(('odom', skid)):
                self.create_subscription(Odometry, ns + name, lambda m, r=r, k=k: self.on_odom(r, k, m), qos_profile_sensor_data)
        for k, name in (('me', self.names[0]), ('rover', self.names[1])):
            self.create_subscription(Odometry, '/%s/%s/trans_map' % (name, topic), lambda m, k=k: self.on_fusion(k, m), 10)
        self.create_subscription(String, gp('team_graph', '/team_graph'), self.on_team, latched)
        self.create_subscription(String, rover + '/rock_map', lambda m: self.on_rocks(m, True), latched)
        self.create_subscription(String, 'rock_map', lambda m: self.on_rocks(m, False), latched)
        self.create_subscription(String, 'goto_status', self.on_status, latched)
        for ns in [m.strip().rstrip('/') for m in gp('mates', '').split(',') if m.strip()]:
            self.create_subscription(String, ns + '/rock_state', self.on_mate, 10)
        self.create_timer(gp('period', 0.5), self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, **e):
        """One JSON line per event; times in s, positions in the rover's planner frame."""
        if self.file:
            r3 = lambda v: round(v, 3) if isinstance(v, float) else [r3(a) for a in v] if isinstance(v, (list, tuple)) else v
            with open(self.file, 'a') as f:
                f.write(json.dumps(dict(robot=self.A.me, **{k: r3(v) for k, v in e.items()})) + '\n')

    # -- inputs --------------------------------------------------------------------------------------------------------
    def on_odom(self, robot, k, m):
        robot.on(k, m)
        if robot is self.robot and k == 0:
            self.frame = m.header.frame_id

    def on_fusion(self, k, m):
        self.M[k] = matrix(m)
        if self.team is None and self.M['me'] is not None:
            self.latest = Frames((self.M['me'][None], None), (self.M['rover'][None], None), 'map fusion')

    def on_team(self, m):
        f = Frames.of_team(json.loads(m.data), *self.names)
        if f is not None:
            self.latest = self.team = f

    def on_rocks(self, m, rover):
        rocks = json.loads(m.data)['rocks']
        if rover:
            self.rover_rocks = rocks
        else:
            self.own_rocks = rocks

    def on_mate(self, m):
        self.A.on_message(json.loads(m.data), self.now())

    def on_status(self, m):
        s = json.loads(m.data)
        self.ahead = s.get('ahead', [])
        if self.sent is None or s.get('goal') is None or None in s['goal'][:2] or math.dist(s['goal'][:2], self.sent[:2]) > 0.05:
            return                                          # about another goal
        self.heard = True
        if self.sent[3] == 'walk':
            if s['state'] in ('arrived', 'failed') and self.rest is None:
                self.rest = self.now() + (self.again if s['state'] == 'arrived' else 0.0)
                self.log(event='walk', t=self.now(), n=self.walked, state=s['state'], reason=s['reason'])
            return
        if s['state'] == 'arrived':
            self.A.arrived(self.now())
        elif s['state'] == 'failed':
            self.A.failed(self.now(), s['reason'], s.get('distance') or 0.0)

    # -- the frames ----------------------------------------------------------------------------------------------------
    def fuse(self, t):
        """Take over the newest frames when they have held still. True: there are some in use."""
        if self.latest is not None and None not in (self.robot.pose, self.rover.pose) and self.robot.W_S is not None and self.rover.W_S is not None:
            W_S = (self.robot.W_S, self.rover.W_S)
            at = move(self.latest.me_to_rover(W_S, *self.robot.pose), *self.robot.pose)
            walked = 0.0 if self.was is None else math.dist(self.robot.pose, self.was[1])
            jump = None if self.was is None else math.dist(at[:2], self.was[0]) - walked
            if jump is None or jump > 1.0:
                self.steady = t
                self.log(event='fusion', t=t, source=self.latest.source, at=at, jump=jump)
            self.was = (at[:2], self.robot.pose)
            if t - self.steady >= self.wait:
                if self.frames is None or self.frames.source != self.latest.source:
                    self.log(event='frames', t=t, source=self.latest.source, at=at)
                self.frames = self.latest
        return self.frames is not None

    def here(self, x, y, now=True):
        """(x, y, yaw) of this robot's W in the rover's W, at (x, y) of this robot's W."""
        return self.frames.me_to_rover((self.robot.W_S, self.rover.W_S), x, y, now)

    def there(self, x, y, a=0.0):
        """Pose in the rover's W -> this robot's W."""
        return move(self.frames.rover_to_me((self.robot.W_S, self.rover.W_S), x, y), x, y, a)

    # -- the loop ------------------------------------------------------------------------------------------------------
    def step(self):
        t = self.now()
        if self.last is not None and t < self.last:         # the clock was reset
            return
        self.last = t
        first = self.frames is None
        if not self.fuse(t):
            if self.first_walk > 0 and self.robot.pose is not None:
                self.look_around(t)
            return
        if first:
            self.log(event='start', t=t, frame=self.here(*self.robot.pose))
        A = self.A
        A.set_pose(*move(self.here(*self.robot.pose), *self.robot.pose)[:2])
        A.set_been([[*move(self.here(x, y, False), x, y)[:2], a, b] for x, y, a, b in self.robot.been])
        A.track = Track(self.rover.path)
        if self.mission > 0 and len(self.rover.been) > 1:
            A.end = self.rover.been[0][3] + self.mission
        A.set_rocks(self.rover_rocks)
        A.set_own([q for r in self.own_rocks for q in move_rocks([r], self.here(r['x'], r['y'], False))])
        before = (A.phase, A.claim and A.claim['id'])
        claim = A.step(t)
        self.send_goal(t, claim)
        self.send_track()
        A.ahead = [move(self.here(x, y), x, y)[:2] for x, y in self.ahead]
        self.mates.publish(String(data=json.dumps([dict(name=k, at=self.there(*at)[:2], ahead=[self.there(*p)[:2] for p in ahead], first=first)
                                                   for k, at, ahead, first in A.others(t)])))
        if t - self.beat >= 1.0 or before != (A.phase, A.claim and A.claim['id']):
            self.beat = t
            self.state.publish(String(data=json.dumps(A.message(t))))
        if t - self.note >= 5.0:
            self.note = t
            S = A.seen(False)
            self.log(event='state', t=t, phase=A.phase, pose=A.pose, way=A.way, pace=A.pace(), rocks=len(A.rocks), robots=sum(A.is_robot(r) for r in A.rocks),
                     unseen_m=A.outline(), unseen_with_visits_m=A.outline(True), unseen_sides=int((~S).sum()),
                     heard=sorted(A.alive(t)))

    def look_around(self, t):
        """Not fused yet: give the map fusion another keyframe, see first_walk."""
        if self.sent is None or self.rest is not None and t >= self.rest and self.walked <= self.walks and self.turns < 4 * self.walks:
            self.start = self.robot.yaw if self.sent is None else self.start
            a = self.start + self.turns * math.pi / 2
            x, y = self.robot.pose
            self.sent, self.sent_t, self.heard, self.rest = (x + self.first_walk * math.cos(a), y + self.first_walk * math.sin(a), a, 'walk'), t, False, None
            self.turns += 1
            self.walked += 1
            self.goal.publish(self.pose_msg(*self.sent[:3]))
        elif self.rest is None and not self.heard and t - self.sent_t > 5.0:
            self.sent_t = t
            self.goal.publish(self.pose_msg(*self.sent[:3]))

    def send_goal(self, t, claim):
        if claim is None:
            if self.sent is not None:                       # nothing to do: stand
                self.sent = None
                self.goal.publish(self.pose_msg(math.nan, math.nan, 0.0))
            return
        if self.A.phase != 'going':
            return
        x, y = claim['view']
        g = self.there(x, y, math.atan2(claim['y'] - y, claim['x'] - x))
        new = self.sent is None or self.sent[3] != claim['id'] or math.dist(self.sent[:2], g[:2]) > 0.5
        if new or (not self.heard and t - self.sent_t > 5.0):       # goto.py answers every goal; again when it did not
            self.sent, self.sent_t, self.heard = (*g, claim['id']), t, False
            self.goal.publish(self.pose_msg(*g))

    def pose_msg(self, x, y, yaw):
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return m

    def send_track(self):
        """The rover's path in this robot's frame, when it has grown or the frames have moved."""
        p = np.array([self.there(x, y) for x, y in self.rover.path])
        if self.drawn is not None and len(p) < len(self.drawn) + 2 and abs(p[:len(self.drawn)] - self.drawn)[:, :2].max(initial=0) < 0.1:
            return
        self.drawn = p
        m = Path()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame
        m.poses = [self.pose_msg(*q) for q in p]
        self.track.publish(m)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(RockAlloc())
