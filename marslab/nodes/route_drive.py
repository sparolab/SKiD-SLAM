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
skipped. Waypoints are world x,y pairs (MarsLab DEM frame, spawn at 0,0).
Several rovers: odom_topic:=/<rover>/GT_Trajectory (MarsLab world frame), cmd_topic:=/<rover>/cmd_vel and
others:=[GT topics of the other rovers]; the rover waits while another rover is within yield_m ahead
(+-yield_deg of its heading). Head-on, both would wait: a rover with priority > 0 that has waited sidestep_after_s
steps sidestep_m to the side farther from the other rovers and holds until no rover is within clear_m, then
resumes. A waypoint that another rover occupies (within 6 m) after that wait is skipped. start_delay_s holds the rover at its start (staggered starts keep rovers apart at shared junctions)."""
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
        self.YIELD_M, self.YIELD_RAD = gp('yield_m', 7.0), math.radians(gp('yield_deg', 50.0))
        self.others, self.waiting, self.t_wait = {}, False, None
        self.PRIO, self.SIDE_AFTER = gp('priority', 0), gp('sidestep_after_s', 15.0)
        self.SIDE_M, self.CLEAR_M = gp('sidestep_m', 8.0), gp('clear_m', 12.0)
        self.DELAY, self.t0 = gp('start_delay_s', 0.0), None
        self.pub = self.create_publisher(Twist, gp('cmd_topic', '/rover/cmd_vel'), 10)
        self.create_subscription(Odometry, gp('odom_topic', '/gt_odom'), self.on_odom, 10)
        for topic in [o for o in gp('others', ['']) if o]:
            self.create_subscription(Odometry, topic, lambda m, k=topic: self.others.__setitem__(
                k, (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'{len(self.wps)} waypoints x {self.loops} loops at {self.V} m/s')

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def blocked(self, x, y, yaw):
        near = any(math.hypot(ox - x, oy - y) < self.YIELD_M and
                   abs(wrap(math.atan2(oy - y, ox - x) - yaw)) < self.YIELD_RAD for ox, oy in self.others.values())
        if near != self.waiting:
            self.waiting = near
            self.get_logger().info(('waiting for a rover ahead' if near else 'path clear') + f' at ({x:.1f}, {y:.1f})')
        return near

    def side_yaw(self, x, y, yaw):
        def score(a):    # distance of the sidestep point to the nearest other rover
            px, py = x + self.SIDE_M * math.cos(a), y + self.SIDE_M * math.sin(a)
            return min((math.hypot(ox - px, oy - py) for ox, oy in self.others.values()), default=0.0)
        return max((wrap(yaw - math.pi / 2), wrap(yaw + math.pi / 2)), key=score)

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
        if self.t0 is None:
            self.t0 = t
        if t - self.t0 < self.DELAY:
            self.pub.publish(c); return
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
            elif self.blocked(x, y, yaw):
                self.t_mode, self.hist = t, []        # waiting is not being stuck
                gx, gy = self.wps[self.i]
                if self.t_wait is None:
                    self.t_wait = t
                elif t - self.t_wait > self.SIDE_AFTER and any(
                        math.hypot(ox - gx, oy - gy) < 6.0 for ox, oy in self.others.values()):
                    self.t_wait = None
                    self.next_wp('waypoint occupied by another rover, skipped')   # e.g. a rover parked there
                    if self.done:
                        self.pub.publish(c); return
                elif self.PRIO > 0 and t - self.t_wait > self.SIDE_AFTER:
                    self.get_logger().info(f'head-on wait at ({x:.1f}, {y:.1f}): sidestepping')
                    self.esc_yaw, self.t_wait = self.side_yaw(x, y, yaw), None
                    self.set_mode('side_turn')
            else:
                self.t_wait = None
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
        elif self.mode == 'side_turn':
            e = wrap(self.esc_yaw - yaw)
            c.angular.z = math.copysign(self.W, e)
            if abs(e) < self.ALIGNED or t - self.t_mode > 30.0:
                self.esc_xy = (x, y); self.set_mode('side_drive')
        elif self.mode == 'side_drive':
            c.linear.x = self.V
            if math.hypot(x - self.esc_xy[0], y - self.esc_xy[1]) > self.SIDE_M or t - self.t_mode > 3 * self.SIDE_M / self.V:
                self.set_mode('hold')
        elif self.mode == 'hold':
            if all(math.hypot(ox - x, oy - y) > self.CLEAR_M for ox, oy in self.others.values()):
                self.get_logger().info(f'clear at ({x:.1f}, {y:.1f}), resuming')
                self.set_mode('turn')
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
