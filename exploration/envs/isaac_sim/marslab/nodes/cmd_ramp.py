#!/usr/bin/env python3
"""ROS 2 (Jazzy): /rover/cmd_vel -> /gsat/cmd_expected, the command passed through the rover's acceleration limit.

GSAT labels a sample by comparing the robot's velocity with cmd_vel. MarsLab ramps each wheel at
max_wheel_accel_rate (0.5 rad/s^2 x 0.2667 m = 0.133 m/s^2 for Perseverance), so a raw 1.2 m/s command is
reached only after ~9 s and every sample would look like slip. The ramped command is what the rover can
reach on firm ground; a lower actual speed then means slip or blocking. Like MarsLab, a command older than
command_timeout is treated as a stop.
After a stop or turn in place MarsLab first re-aligns the steering (~2 s standing), so the ramp starts only
start_delay after the command turns positive; measured acceleration is ~0.11 m/s^2."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdRamp(Node):
    def __init__(self):
        super().__init__('cmd_ramp')
        self.a = self.declare_parameter('linear_accel', 0.11).value
        self.delay = self.declare_parameter('start_delay', 2.0).value
        self.t_start = None   # when the command last turned positive
        self.timeout = self.declare_parameter('command_timeout', 0.5).value
        self.cmd, self.t_cmd, self.v, self.t = Twist(), None, 0.0, None
        self.pub = self.create_publisher(Twist, '/gsat/cmd_expected', 10)
        self.create_subscription(Twist, '/rover/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.02, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.cmd, self.t_cmd = m, self.now()

    def step(self):
        t = self.now()
        if self.t is None or t <= self.t:
            self.t = t; return
        dt, self.t = t - self.t, t
        target = self.cmd.linear.x if self.t_cmd is not None and t - self.t_cmd < self.timeout else 0.0
        if target > 0.0 and self.v <= 0.0 and self.t_start is None:
            self.t_start = t
        if target <= 0.0:
            self.t_start = None
        if target > 0.0 and self.t_start is not None and t - self.t_start < self.delay:
            target = 0.0
        dv = max(-self.a * dt, min(self.a * dt, target - self.v))
        self.v += dv
        # GSAT keeps only forward driving toward a forward command: stops, turns in place and reversing are published
        # as 0, which it skips (the rover is braking or turning then, so its speed says nothing about the terrain).
        out = Twist(); out.linear.x = max(0.0, self.v) if target > 0.0 else 0.0; out.angular.z = self.cmd.angular.z
        self.pub.publish(out)


rclpy.init(); rclpy.spin(CmdRamp())
