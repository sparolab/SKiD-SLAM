#!/usr/bin/env python3
"""Pure-pursuit follower (rclpy port of bridge/follower.py): PCI trajectory -> /rover/cmd_vel; at the end of
a path the rover turns in place to the path's final heading.

MarsLab brakes, re-aligns the wheels and only then drives whenever the steering geometry (the w/v ratio)
changes (main_loop._coordinate_steering). The original law (w = 1.2 e, v = V cos e) changes it every tick, so
the rover stop-and-goes. With discrete_steer (default) the command uses three arcs only: straight, or
+-w_arc at constant speed V, switched with hysteresis (arc_on_rad / arc_off_rad); errors above
turn_in_place_rad are turned in place. discrete_steer:=false restores the original law.

Two options, off by default (0). The wide arcs (v / w_arc = 8 m) can carry the rover far beside a path that bends:
  off_path_m   farther than this beside the path, turn in place towards it before driving on
  stuck_s      there is a path but the rover moved less than stuck_m and turned less than 0.3 rad in this time
               (e.g. a wheel against a rock):
               back up back_m straight (at most back_s), turn towards the path, go on; at most stuck_tries times per 5 m"""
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
        self.OFF, self.STUCK_S, self.STUCK_M = gp('off_path_m', 0.0), gp('stuck_s', 0.0), gp('stuck_m', 0.3)
        self.BACK_M, self.BACK_S, self.TRIES = gp('back_m', 1.5), gp('back_s', 4.0), gp('stuck_tries', 3)
        self.line, self.mark, self.back, self.tried = [], None, None, []
        self.arc, self.turning = 0, False
        self.path, self.goal_yaw, self.pose = [], None, None
        self.create_subscription(MultiDOFJointTrajectory, 'gbp/trajectory', self.on_traj, 1)
        self.create_subscription(Odometry, 'odom', self.on_odom, 1)
        self.pub = self.create_publisher(Twist, gp('cmd_topic', '/rover/cmd_vel'), 1)
        self.create_timer(0.1, self.step)

    def on_traj(self, m):
        pts = [p.transforms[0] for p in m.points if p.transforms]
        self.path = [(t.translation.x, t.translation.y) for t in pts]
        self.goal_yaw = yaw_of(pts[-1].rotation) if pts else None
        self.line = list(self.path)

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))

    def beside(self, x, y):
        """Distance from the path."""
        best = math.inf
        for (ax, ay), (bx, by) in zip(self.line, self.line[1:] or self.line):
            dx, dy = bx - ax, by - ay
            u = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / max(dx * dx + dy * dy, 1e-9)))
            best = min(best, math.hypot(ax + u * dx - x, ay + u * dy - y))
        return best

    def backing(self, c):
        """Option stuck_s: True while the rover backs away from an obstacle."""
        now, (x, y, th) = self.get_clock().now().nanoseconds * 1e-9, self.pose
        if self.back:
            t0, x0, y0 = self.back
            if math.hypot(x - x0, y - y0) < self.BACK_M and now - t0 < self.BACK_S:
                c.linear.x = -0.5 * self.V
                return True
            self.back, self.mark, self.turning = None, None, True
        if self.mark is None or math.hypot(x - self.mark[1], y - self.mark[2]) > self.STUCK_M or abs(wrap(th - self.mark[3])) > 0.3:
            self.mark = (now, x, y, th)
        elif now - self.mark[0] > self.STUCK_S:
            self.tried = [p for p in self.tried if math.hypot(x - p[0], y - p[1]) < 5.0]
            self.mark = (now, x, y, th)
            if len(self.tried) < self.TRIES:
                self.tried.append((x, y))
                self.back = (now, x, y)
                self.get_logger().warn('no progress at (%.2f, %.2f), %.2f m beside the path: backing up' % (x, y, self.beside(x, y)))
                c.linear.x = -0.5 * self.V
                return True
        return False

    def step(self):
        c = Twist()
        if not (self.pose and self.path):      # waiting is not being stuck
            self.mark, self.back = None, None
        elif self.STUCK_S > 0 and self.backing(c):
            self.pub.publish(c)
            return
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
                    if self.OFF > 0 and abs(e) > self.ARC_ON and self.beside(x, y) > self.OFF:
                        self.turning = True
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


if __name__ == '__main__':
    rclpy.init(); rclpy.spin(Follower())
