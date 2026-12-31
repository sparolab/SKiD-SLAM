#!/usr/bin/env python3
"""ROS 2 (Jazzy): walk to a given point (route.py plans), for a robot that does not explore.

goal (PoseStamped: position, and the heading at the end), odom, travel_map (CUTE's cost with its elevation layer) and, optional,
track (Path, latched: where another robot has driven, in this frame) -> gbp/trajectory as PCI publishes it (follower.py drives it
and turns to the last heading), goto_status (JSON, latched): state driving | arrived | failed | stopped, reason, goal, distance
to it [m], length of the route left [m], ahead: the points of the next 4 m it is about to walk. A new goal replaces the old one; a goal with NaN as position stops the robot.

Limits of the robot (config/robots/<robot>.yaml, nodes: goto): radius [m], max_slope_deg, max_cost (CUTE's cost), trust (the map
counts within this distance of the robot [m]), track_half_width
[m] = half the width of the robot that drove the track - radius - error between the two maps. start_radius: ground around the
place of the first goal that the lidar cannot see and that may be walked on (PCI's initial motion makes the same assumption).
mate_keep [m] (0: off): keep this far from the other walking robots, whose places and next metres rock_alloc.py sends on `mates` (JSON);
one that finds no way round them stands, and gives the goal back after mate_wait_s."""
import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Transform
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from route import DEFAULTS, Ground, Walk  # noqa: E402


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def layer(g, name):
    """Layer of a grid map as [i, j] with x falling along i and y along j, or None."""
    if name not in g.layers:
        return None
    a = g.data[g.layers.index(name)]
    rows, cols = a.layout.dim[1].size, a.layout.dim[0].size      # dims: column_index, row_index
    return np.roll(np.array(a.data, np.float32).reshape(cols, rows).T, (-g.outer_start_index, -g.inner_start_index), (0, 1))


class Goto(Node):
    def __init__(self):
        super().__init__('goto')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.P = {k: gp(k, v) for k, v in DEFAULTS.items()}
        self.start_radius = gp('start_radius', 2.0)
        self.walk_params = {k: gp(k, v) for k, v in dict(arrive_m=1.0, arrive_rad=0.3, still_s=20.0, sure_s=5.0, detour=2.5, detour_m=10.0, mate_wait_s=30.0).items()}
        self.mates = []
        self.ground, self.walk, self.pose, self.track, self.frame, self.warned = None, None, None, None, '', False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MultiDOFJointTrajectory, 'gbp/trajectory', 1)
        self.status = self.create_publisher(String, 'goto_status', latched)
        self.create_subscription(Odometry, 'odom', self.on_odom, 1)
        self.create_subscription(GridMap, 'travel_map', self.on_map, 1)
        self.create_subscription(Path, 'track', self.on_track, latched)
        self.create_subscription(PoseStamped, 'goal', self.on_goal, 1)
        self.create_subscription(String, 'mates', self.on_mates, 1)
        self.create_timer(gp('period', 1.0), self.step)

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        self.frame = m.header.frame_id

    def on_map(self, m):
        cost, z = layer(m, 'traversability'), layer(m, 'elevation')
        if cost is None or self.pose is None:
            return
        if z is None and not self.warned:
            self.warned = True
            self.get_logger().warn('travel_map has no elevation: slopes are not checked')
        if self.ground is None:
            self.ground = Ground(m.info.resolution, **self.P)
        self.ground.add_map((m.info.pose.position.x, m.info.pose.position.y), cost, z, self.pose)

    def on_track(self, m):
        self.track = np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]).reshape(-1, 2)
        if self.wrong(m.header.frame_id):
            self.get_logger().error('track in frame %s, the map is in %s: not used' % (m.header.frame_id, self.frame))
            self.track = None

    def on_mates(self, m):
        self.mates = [(q['at'], q['ahead'], q['first']) for q in json.loads(m.data)]

    def wrong(self, frame):
        return bool(frame and self.frame and frame != self.frame)

    def on_goal(self, m):
        p = m.pose.position
        self.goal = (p.x, p.y, yaw_of(m.pose.orientation))
        self.walk = None
        if not (math.isfinite(p.x) and math.isfinite(p.y)):
            self.end('stopped', '')
        elif self.wrong(m.header.frame_id):
            self.end('failed', 'goal in frame %s, the map is in %s' % (m.header.frame_id, self.frame))
        else:
            self.walk = True                                      # begins with the first pose and map (step)
            self.step()

    def step(self):
        if self.walk is None:
            return
        if self.pose is None or self.ground is None:
            return self.report('driving', 'waiting for %s' % ('odom' if self.pose is None else 'travel_map'))
        if self.walk is True:
            self.walk = Walk(self.ground, self.goal[:2], self.goal[2], **self.walk_params)
            if not self.ground.free.any():
                self.ground.free_around(self.pose[:2], self.start_radius)
        points, state, why = self.walk.step(self.get_clock().now().nanoseconds * 1e-9, self.pose, self.track, self.mates)
        if state == 'arrived':                                    # the follower has ended the path itself and stands
            self.report(state, why)
            self.walk = None
        elif state == 'failed':
            self.end(state, why)
        else:
            if points is not None and not len(points):
                self.pub.publish(MultiDOFJointTrajectory())       # no points: the follower stops
            elif points is not None:
                self.send(points)
            self.report(state, why)

    def end(self, state, why):
        self.pub.publish(MultiDOFJointTrajectory())               # no points: the follower stops
        self.report(state, why)
        self.walk = None

    def send(self, pts):
        """One point per transform with the heading along the path; the goal's heading at the goal."""
        d = np.diff(pts, axis=0)
        yaw = np.arctan2(d[:, 1], d[:, 0])
        yaw = np.r_[yaw, self.goal[2] if self.walk.sent[1] else yaw[-1]]
        m = MultiDOFJointTrajectory(joint_names=['base_link'])
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame
        for (x, y), a in zip(pts, yaw):
            t = Transform()
            t.translation.x, t.translation.y = float(x), float(y)
            t.rotation.z, t.rotation.w = math.sin(a / 2), math.cos(a / 2)
            m.points.append(MultiDOFJointTrajectoryPoint(transforms=[t]))
        self.pub.publish(m)

    def report(self, state, why):
        w = self.walk if isinstance(self.walk, Walk) else None
        num = lambda v: round(float(v), 2) if math.isfinite(v) else None
        off = math.hypot(self.pose[0] - self.goal[0], self.pose[1] - self.goal[1]) if self.pose else math.inf
        self.status.publish(String(data=json.dumps(dict(state=state, reason=why, goal=[num(v) for v in self.goal], distance=num(off),
                                                        left=num(w.left) if w else None,
                                                        ahead=[[num(v) for v in q] for q in w.ahead(self.pose[:2])[::2]] if w and state == 'driving' and self.pose else []))))
        if state in ('arrived', 'failed'):
            self.get_logger().info('%s %s, %.2f m from the goal' % (state, why, off))


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(Goto())
