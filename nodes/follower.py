#!/usr/bin/env python3
"""Pure-pursuit follower (rclpy port of bridge/follower.py): PCI trajectory -> /rover/cmd_vel; at the end of
a path the rover turns in place to the path's final heading.

MarsLab brakes, re-aligns the wheels and only then drives whenever the steering geometry (the w/v ratio)
changes (main_loop._coordinate_steering). The original law (w = 1.2 e, v = V cos e) changes it every tick, so
the rover stop-and-goes. With discrete_steer (default) the command uses three arcs only: straight, or
+-w_arc at constant speed V, switched with hysteresis (arc_on_rad / arc_off_rad); errors above
turn_in_place_rad are turned in place. discrete_steer:=false restores the original law."""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import MultiDOFJointTrajectory


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return math.atan2(math.sin(a), math.cos(a))


class Follower(Node):
    def __init__(self):
        super().__init__('marslab_follower')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.V, self.W, self.LA, self.TURN = gp('v', 1.2), gp('w', 0.5), gp('lookahead', 2.5), gp('turn_in_place_rad', 1.0)
        self.DISCRETE, self.W_ARC = gp('discrete_steer', True), gp('w_arc', 0.15)
        self.ARC_ON, self.ARC_OFF, self.ALIGNED = gp('arc_on_rad', 0.2), gp('arc_off_rad', 0.05), gp('aligned_rad', 0.08)
        self.arc, self.turning = 0, False
        self.path, self.goal_yaw, self.pose = [], None, None
        self.create_subscription(MultiDOFJointTrajectory, '/gbp/trajectory', self.on_traj, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.pub = self.create_publisher(Twist, gp('cmd_topic', '/rover/cmd_vel'), 1)
        self.create_timer(0.1, self.step)

    def on_traj(self, m):
        pts = [p.transforms[0] for p in m.points if p.transforms]
        self.path = [(t.translation.x, t.translation.y) for t in pts]
        self.goal_yaw = yaw_of(pts[-1].rotation) if pts else None

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))

    def step(self):
        c = Twist()
        if self.pose and self.path:
            x, y, th = self.pose
            while len(self.path) > 1 and math.hypot(self.path[0][0] - x, self.path[0][1] - y) < self.LA:
                self.path.pop(0)
            gx, gy = self.path[0]
            if len(self.path) == 1 and math.hypot(gx - x, gy - y) < 0.4:
                self.path = []
            else:
                e = wrap(math.atan2(gy - y, gx - x) - th)
                if self.DISCRETE:
                    self.discrete(c, e)
                else:
                    c.angular.z = max(-self.W, min(self.W, 1.2 * e))
                    c.linear.x = 0.0 if abs(e) > self.TURN else self.V * max(0.3, math.cos(e))
        elif self.pose and self.goal_yaw is not None:
            e = wrap(self.goal_yaw - self.pose[2])
            if abs(e) < 0.15: self.goal_yaw = None
            else: c.angular.z = max(-self.W, min(self.W, 1.5 * e))
        self.pub.publish(c)

    def discrete(self, c, e):
        if abs(e) > self.TURN:
            self.turning = True
        elif abs(e) < self.ALIGNED:
            self.turning = False
        if self.turning:
            self.arc = 0
            c.angular.z = math.copysign(self.W, e)
            return
        if abs(e) > self.ARC_ON:
            self.arc = 1 if e > 0 else -1
        elif abs(e) < self.ARC_OFF or self.arc * e < 0:
            self.arc = 0
        c.linear.x, c.angular.z = self.V, self.arc * self.W_ARC


rclpy.init(); rclpy.spin(Follower())
