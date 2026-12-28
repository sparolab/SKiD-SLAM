#!/usr/bin/env python3
"""ROS 2 (Jazzy): the robot drives a recorded route at the recorded pace, instead of exploring (comparisons on the same route).

file (JSON): {"points": [[t, x, y], ...]}: where the robot was t seconds after it first moved, in its planner's world frame (origin
at its start, axes of the scene); tools/make_route.py writes it. Begins with a message on route_start (std_msgs/Empty).
-> gbp/trajectory (what PCI sends; follower.py drives it): the route up to the place where the recorded robot is `ahead` s later,
sent again whenever that place is `step` m farther. So it stops where the recorded one stopped, and a robot that falls behind drives
the same way later: the way is always the same, the times are as near as the follower gets.
route_state (JSON, 1 Hz): time of the route, metres of it done, distance beside it."""
import json
import math

import numpy as np


class Route:
    def __init__(self, points, ahead=6.0, step=1.0):
        p = np.asarray(points, float)
        self.t, self.p = p[:, 0] - p[0, 0], p[:, 1:3]
        self.s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(self.p, axis=0).T))]
        self.ahead, self.step, self.at, self.sent = ahead, step, 0, -1e9

    def next(self, t, x, y):
        """-> points to drive now, or None while the last ones are still right."""
        k = np.where((self.s >= self.s[self.at] - 0.5) & (self.s <= self.s[self.at] + 5.0))[0]      # not across to a later pass
        self.at = max(self.at, int(k[np.hypot(*(self.p[k] - (x, y)).T).argmin()]))
        front = min(int(np.searchsorted(self.t, t + self.ahead, side='right')), len(self.t)) - 1
        end = front == len(self.t) - 1
        if self.s[front] - self.sent < (0.05 if end else self.step) or self.s[front] - self.s[self.at] < 0.3:
            return None
        self.sent = self.s[front]
        s = np.unique(np.r_[np.arange(self.s[self.at], self.s[front], 0.5), self.s[front]])
        return np.c_[np.interp(s, self.s, self.p[:, 0]), np.interp(s, self.s, self.p[:, 1])]

    def beside(self, x, y):
        a, b = max(self.at - 5, 0), self.at + 6
        return float(np.hypot(*(self.p[a:b] - (x, y)).T).min())


def main():
    import rclpy
    from geometry_msgs.msg import Transform
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Empty, String
    from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

    class DriveRoute(Node):
        def __init__(self):
            super().__init__('drive_route')
            gp = lambda n, d: self.declare_parameter(n, d).value
            with open(gp('file', '')) as f:
                self.route = Route(json.load(f)['points'], gp('ahead', 6.0), gp('step', 1.0))
            self.pose, self.frame, self.t0, self.told = None, 'world', None, -1e9
            self.pub = self.create_publisher(MultiDOFJointTrajectory, 'gbp/trajectory', 1)
            self.state = self.create_publisher(String, 'route_state', 10)
            self.create_subscription(Odometry, 'odom', self.on_odom, 1)
            self.create_subscription(Empty, 'route_start', self.on_start, 1)
            self.create_timer(0.2, self.tick)

        def on_odom(self, m):
            self.pose, self.frame = (m.pose.pose.position.x, m.pose.pose.position.y), m.header.frame_id

        def on_start(self, _):
            if self.t0 is None:
                self.t0 = self.get_clock().now().nanoseconds * 1e-9
                self.get_logger().info('route started: %.0f m in %.0f s' % (self.route.s[-1], self.route.t[-1]))

        def tick(self):
            if self.t0 is None or self.pose is None:
                return
            t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
            p = self.route.next(t, *self.pose)
            if p is not None and len(p) > 1:
                d = np.diff(p, axis=0)
                yaw = np.arctan2(d[:, 1], d[:, 0])
                m = MultiDOFJointTrajectory(joint_names=['base_link'])
                m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame
                for (x, y), a in zip(p, np.r_[yaw, yaw[-1]]):
                    q = Transform()
                    q.translation.x, q.translation.y = float(x), float(y)
                    q.rotation.z, q.rotation.w = math.sin(a / 2), math.cos(a / 2)
                    m.points.append(MultiDOFJointTrajectoryPoint(transforms=[q]))
                self.pub.publish(m)
            if t - self.told >= 1.0:
                self.told = t
                self.state.publish(String(data=json.dumps(dict(t=round(t, 1), done=round(float(self.route.s[self.route.at]), 2),
                                                               beside=round(self.route.beside(*self.pose), 2)))))

    rclpy.init()
    rclpy.spin(DriveRoute())


if __name__ == '__main__':
    main()
