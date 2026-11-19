#!/usr/bin/env python3
"""Pure-pursuit follower (rclpy port of bridge/follower.py, same control law): PCI trajectory ->
/rover/cmd_vel; at the end of a path the rover turns in place to the path's final heading."""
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
        self.path, self.goal_yaw, self.pose = [], None, None
        self.create_subscription(MultiDOFJointTrajectory, '/gbp/trajectory', self.on_traj, 1)
        self.create_subscription(Odometry, '/gt_odom', self.on_odom, 1)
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
                c.angular.z = max(-self.W, min(self.W, 1.2 * e))
                c.linear.x = 0.0 if abs(e) > self.TURN else self.V * max(0.3, math.cos(e))
        elif self.pose and self.goal_yaw is not None:
            e = wrap(self.goal_yaw - self.pose[2])
            if abs(e) < 0.15: self.goal_yaw = None
            else: c.angular.z = max(-self.W, min(self.W, 1.5 * e))
        self.pub.publish(c)


rclpy.init(); rclpy.spin(Follower())
