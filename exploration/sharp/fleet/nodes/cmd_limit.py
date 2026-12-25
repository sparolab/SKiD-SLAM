#!/usr/bin/env python3
"""Rate limiter between the follower and the rover: cmd_vel_raw -> /cmd_vel at 20 Hz with acceleration limits.
In lunar gravity a step from 0.3 m/s to 0, or a sudden steering change, tipped MARE's Leo_Raph over. Without input
for 0.5 s the target becomes 0 (ramped)."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Limit(Node):
    def __init__(self):
        super().__init__('cmd_limit')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.acc_v, self.acc_w, self.timeout = gp('acc_v', 0.1), gp('acc_w', 0.2), gp('timeout', 0.5)
        self.target, self.cur, self.last_in, self.last_t = (0.0, 0.0), [0.0, 0.0], None, None
        self.create_subscription(Twist, 'cmd_vel_raw', self.on_cmd, 10)
        self.pub = self.create_publisher(Twist, gp('cmd_topic', '/cmd_vel'), 10)
        self.create_timer(0.05, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.target, self.last_in = (m.linear.x, m.angular.z), self.now()

    def step(self):
        t = self.now()
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        target = self.target if self.last_in is not None and t - self.last_in < self.timeout else (0.0, 0.0)
        for i, acc in ((0, self.acc_v), (1, self.acc_w)):
            self.cur[i] += max(-acc * dt, min(acc * dt, target[i] - self.cur[i]))
        c = Twist(); c.linear.x, c.angular.z = self.cur
        self.pub.publish(c)


rclpy.init(); rclpy.spin(Limit())
