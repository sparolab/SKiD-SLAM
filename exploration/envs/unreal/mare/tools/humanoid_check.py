#!/usr/bin/env python3
"""Walks one humanoid through a fixed cmd_vel plan and checks its sensors:
  python3 humanoid_check.py [NS]     NS: empty for robot 1, rover2, ... (in $JAZZY_CT with ROS2_ENV, scripts/env.sh)
5 s standing, 40 s at 0.4 m/s, 12 s turning in place at 0.5 rad/s, 13 s arc (0.3 m/s, -0.3 rad/s), 5 s standing: 75 sim s.
Prints per phase the ground-truth motion, then falls, largest tilt, sensor rates in simulation time, gaps and ordering
of the stamps, the stamps' lag behind /clock on arrival, and the real-time factor."""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Bool

PLAN = [('stand', 5, 0.0, 0.0), ('forward', 40, 0.4, 0.0), ('turn', 12, 0.0, 0.5), ('arc', 13, 0.3, -0.3), ('stop', 5, 0.0, 0.0)]
P = '/' + sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else ''
rclpy.init()
n = rclpy.create_node('humanoid_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
clock = lambda: n.get_clock().now().nanoseconds * 1e-9
stamp = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
odom, S, acc, returns, fallen = [], {'odom': [], 'imu': [], 'lidar': []}, [], [], [False]


def on_odom(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    odom.append((stamp(m), p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)),
                 math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2)))))))
    S['odom'].append((stamp(m), clock()))


def on_imu(m):
    S['imu'].append((stamp(m), clock())); a = m.linear_acceleration; acc.append((a.x, a.y, a.z))


def on_lidar(m):
    S['lidar'].append((stamp(m), clock()))
    x = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)[:, :4].copy().view(np.float32)
    returns.append((m.height, m.width, int(np.isfinite(x).sum())))


n.create_subscription(Odometry, P + '/odom', on_odom, 50)
n.create_subscription(Imu, P + '/imu/data', on_imu, 1000)
n.create_subscription(PointCloud2, P + '/lidar/points', on_lidar, qos_profile_sensor_data)
n.create_subscription(Bool, P + '/fallen', lambda m: fallen.__setitem__(0, fallen[0] or m.data),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
pub = n.create_publisher(Twist, P + '/cmd_vel', 10)
t_wall = time.time()
while not (odom and S['imu'] and S['lidar'] and clock() > 0):
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t_wall > 60:
        sys.exit('no data on %s after 60 s: odom %d, imu %d, lidar %d' % (P or '/', len(odom), len(S['imu']), len(S['lidar'])))
for s in S.values():
    s.clear()
odom.clear(); acc.clear(); returns.clear()
c0, w0 = clock(), time.time()
for name, dur, v, w in PLAN:
    a, end, last = len(odom), clock() + dur, 0.0
    while clock() < end:
        if clock() - last > 0.05:
            last = clock(); c = Twist(); c.linear.x, c.angular.z = v, w; pub.publish(c)
        rclpy.spin_once(n, timeout_sec=0.01)
    O = np.array(odom[a:]); dt = O[-1, 0] - O[0, 0]
    print('%-8s cmd %.1f m/s %5.1f rad/s | moved %6.2f m, path speed %.2f m/s, yaw %6.1f deg (%5.2f rad/s) | max tilt %4.1f deg%s' % (
        name, v, w, math.hypot(*(O[-1, 1:3] - O[0, 1:3])), math.hypot(*(O[-1, 1:3] - O[0, 1:3])) / dt,
        math.degrees(np.unwrap(O[:, 4])[-1] - O[0, 4]), (np.unwrap(O[:, 4])[-1] - O[0, 4]) / dt, O[:, 5].max(),
        '  FALLEN' if fallen[0] else ''), flush=True)
sim, wall = clock() - c0, time.time() - w0
print('SUMMARY %s: %s after %.0f sim s, RTF %.2f, max tilt %.1f deg' % (P or '/', 'FELL' if fallen[0] else 'no fall', sim, sim / wall, max(o[5] for o in odom)))
for k, s in S.items():
    A = np.array(s); d = np.diff(A[:, 0])
    print('  %-5s %6.1f Hz (sim), largest gap %.3f s, out of order %d, lag behind /clock median %.3f max %.3f s' % (
        k, (len(A) - 1) / (A[-1, 0] - A[0, 0]), d.max(), int((d <= 0).sum()), np.median(A[:, 1] - A[:, 0]), (A[:, 1] - A[:, 0]).max()))
print('  mean specific force %s m/s^2, |mean| %.3f; cloud %d x %d, returns median %d' % (
    np.round(np.mean(acc, 0), 2).tolist(), np.linalg.norm(np.mean(acc, 0)), *returns[0][:2], np.median([r[2] for r in returns])))
