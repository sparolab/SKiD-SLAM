#!/usr/bin/env python3
"""ROS 2 (Jazzy): drive the rover along a fixed waypoint route on GT pose (for GSAT data collection).

GSAT labels a sample by how well the rover follows its command, so the route is driven at one steady speed
and no steering; the label then reflects the terrain (slip, blocking), not the controller.
MarsLab brakes and re-aligns the wheels whenever the steering geometry changes (_coordinate_steering), so a
continuously varying yaw command makes the rover stop-and-go. The driver therefore turns in place to face the
waypoint (linear 0, which GSAT skips) and drives straight; it re-aligns only when the heading error exceeds
realign_rad.
Rocks and ridge steps stall the wheels. When the rover moves less than stuck_m in stuck_s while driving, it
backs up (straight), turns escape_rad to alternating sides, drives escape_m forward and resumes; the same
happens after turn_timeout_s of turning in place without aligning. A waypoint that fails max_escapes times is
skipped. Waypoints are world x,y pairs (MarsLab DEM frame, spawn at 0,0)."""
import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RouteDrive(Node):
    def __init__(self):
        super().__init__('route_drive')
        gp = lambda n, d: self.declare_parameter(n, d).value
        w = gp('waypoints', [0.0, 0.0])
        self.wps = [(w[i], w[i + 1]) for i in range(0, len(w) - 1, 2)]
        self.loops, self.V, self.W = gp('loops', 1), gp('v', 0.6), gp('w_max', 0.2)
        self.REALIGN, self.ALIGNED, self.TOL = gp('realign_rad', 0.15), gp('aligned_rad', 0.04), gp('reach_m', 2.0)
        self.STUCK_S, self.STUCK_M, self.TURN_S = gp('stuck_s', 8.0), gp('stuck_m', 0.5), gp('turn_timeout_s', 30.0)
        self.BACK_S, self.ESC_RAD, self.ESC_M, self.MAX_ESC = gp('back_s', 5.0), gp('escape_rad', 0.8), gp('escape_m', 5.0), gp('max_escapes', 3)
        self.i, self.loop, self.pose, self.done = 0, 0, None, False
        self.mode, self.t_mode, self.hist, self.escapes, self.side = 'turn', None, [], 0, 1.0
        self.esc_yaw, self.esc_xy = 0.0, (0.0, 0.0)
        self.pub = self.create_publisher(Twist, '/rover/cmd_vel', 10)
        self.create_subscription(Odometry, '/gt_odom', self.on_odom, 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'{len(self.wps)} waypoints x {self.loops} loops at {self.V} m/s')

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_mode(self, m):
        self.mode, self.t_mode, self.hist = m, self.now(), []

    def next_wp(self, why):
        x, y, _ = self.pose
        self.i, self.escapes = self.i + 1, 0
        if self.i == len(self.wps):
            self.i, self.loop = 0, self.loop + 1
            self.get_logger().info(f'loop {self.loop} done')
            if self.loop >= self.loops:
                self.done = True; self.get_logger().info('route done'); return
        gx, gy = self.wps[self.i]
        self.get_logger().info(f'{why}; -> waypoint {self.i} ({gx:.0f}, {gy:.0f}) from ({x:.1f}, {y:.1f})')
        self.set_mode('turn')

    def step(self):
        c, t = Twist(), self.now()
        if self.pose is None or self.done:
            self.pub.publish(c); return
        if self.t_mode is None:
            self.t_mode = t
        x, y, yaw = self.pose
        gx, gy = self.wps[self.i]
        if self.mode in ('turn', 'drive') and math.hypot(gx - x, gy - y) < self.TOL:
            self.next_wp('reached')
            if self.done:
                self.pub.publish(c); return
            gx, gy = self.wps[self.i]
        if self.mode in ('turn', 'drive'):
            e = wrap(math.atan2(gy - y, gx - x) - yaw)
            if self.mode == 'drive' and abs(e) > self.REALIGN:
                self.set_mode('turn')
            elif self.mode == 'turn' and abs(e) < self.ALIGNED:
                self.set_mode('drive')
            if self.mode == 'turn':
                c.angular.z = math.copysign(self.W, e)
                if t - self.t_mode > self.TURN_S:   # e.g. turning on top of a rock without getting anywhere
                    self.escapes += 1
                    self.get_logger().info(f'turn timeout at ({x:.1f}, {y:.1f}), escape {self.escapes}')
                    if self.escapes > self.MAX_ESC:
                        self.next_wp('skipped after escapes')
                    else:
                        self.side = -self.side; self.esc_yaw = wrap(yaw + self.side * self.ESC_RAD); self.set_mode('back')
            else:
                c.linear.x = self.V
                self.hist.append((t, x, y))
                while self.hist and self.hist[0][0] < t - self.STUCK_S:
                    self.hist.pop(0)
                if t - self.t_mode > self.STUCK_S and math.hypot(x - self.hist[0][1], y - self.hist[0][2]) < self.STUCK_M:
                    self.escapes += 1
                    self.get_logger().info(f'stuck at ({x:.1f}, {y:.1f}), escape {self.escapes}')
                    if self.escapes > self.MAX_ESC:
                        self.next_wp('skipped after escapes')
                    else:
                        self.side = -self.side
                        self.esc_yaw = wrap(yaw + self.side * self.ESC_RAD)
                        self.set_mode('back')
        elif self.mode == 'back':
            c.linear.x = -0.5 * self.V
            if t - self.t_mode > self.BACK_S:
                self.set_mode('esc_turn')
        elif self.mode == 'esc_turn':
            e = wrap(self.esc_yaw - yaw)
            c.angular.z = math.copysign(self.W, e)
            if abs(e) < self.ALIGNED or t - self.t_mode > 30.0:
                self.esc_xy = (x, y); self.set_mode('esc_drive')
        elif self.mode == 'esc_drive':
            c.linear.x = self.V
            if math.hypot(x - self.esc_xy[0], y - self.esc_xy[1]) > self.ESC_M or t - self.t_mode > 3 * self.ESC_M / self.V:
                self.set_mode('turn')
        self.pub.publish(c)


rclpy.init(); n = RouteDrive()
while rclpy.ok() and not n.done:
    rclpy.spin_once(n, timeout_sec=0.1)
for _ in range(20):
    n.pub.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.05)
