#!/usr/bin/env python3
"""Does a walking robot follow cmd_vel without falling?  python3 tools/walk_check.py [ROVER] [OUT.csv]
Drives /<rover>/cmd_vel through a fixed plan (stand, straight, arc, straight, turns in place, straight, stand; 95 sim s
of motion) on a running simulation and prints, per part, the commanded and measured forward speed and yaw rate, the
largest body tilt, and at the end the topic rates in sim time. A fall: tilt over 45 deg or the body 0.5 m down
relative to its path. CSV: t, x, y, z, yaw, tilt."""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, PointCloud2

PLAN = [('stand', 10, 0.0, 0.0), ('straight', 30, 0.3, 0.0), ('arc', 15, 0.3, 0.2), ('straight', 15, 0.3, 0.0),
        ('turn left', 10, 0.0, 0.4), ('turn right', 10, 0.0, -0.4), ('straight', 15, 0.3, 0.0), ('stand', 10, 0.0, 0.0)]
argv = remove_ros_args(sys.argv)
rover, out = argv[1] if len(argv) > 1 else 'rover', argv[2] if len(argv) > 2 else None
rclpy.init()
n = rclpy.create_node('walk_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
rows, stamps = [], {'imu': [], 'lidar/points': []}
stamp = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def on_gt(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows.append((stamp(m), p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)),
                 math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2)))))))


qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
n.create_subscription(Odometry, f'/{rover}/GT_Trajectory', on_gt, qos)
n.create_subscription(Imu, f'/{rover}/imu', lambda m: stamps['imu'].append(stamp(m)), qos)
n.create_subscription(PointCloud2, f'/{rover}/lidar/points', lambda m: stamps['lidar/points'].append(stamp(m)), qos)
pub = n.create_publisher(Twist, f'/{rover}/cmd_vel', 10)
while rclpy.ok() and not rows:
    rclpy.spin_once(n, timeout_sec=0.1)
t_start, last, fell = rows[-1][0], -1.0, None
for name, dur, v, w in PLAN:
    k0, t0 = len(rows) - 1, rows[-1][0]
    while rclpy.ok() and rows[-1][0] - t0 < dur and fell is None:
        if rows[-1][0] - last >= 0.05:
            c = Twist(); c.linear.x, c.angular.z = v, w
            pub.publish(c); last = rows[-1][0]
        rclpy.spin_once(n, timeout_sec=0.1)
        if rows[-1][5] > 45.0 or rows[-1][3] < np.median([r[3] for r in rows[-150:]]) - 0.5:
            fell = rows[-1][0] - t_start
    R = np.array(rows[k0:])
    T, yaw = R[-1, 0] - R[0, 0], np.unwrap(R[:, 4])
    d = np.diff(R[:, 1:3], axis=0)
    fwd = float(np.sum(d[:, 0] * np.cos(yaw[:-1]) + d[:, 1] * np.sin(yaw[:-1])))
    print(f'{name:10s} {T:4.0f} s  v {fwd / T:5.2f} (cmd {v:.2f}) m/s  w {(yaw[-1] - yaw[0]) / T:5.2f} (cmd {w:.2f}) rad/s  '
          f'moved {np.linalg.norm(R[-1, 1:3] - R[0, 1:3]):5.2f} m  max tilt {R[:, 5].max():4.1f} deg', flush=True)
    if fell is not None:
        break
pub.publish(Twist())
R = np.array(rows)
T = R[-1, 0] - R[0, 0]
rate = lambda s: (len(s) - 1) / (s[-1] - s[0]) if len(s) > 1 else 0.0
gap = lambda s: 1e3 * float(np.max(np.diff(s))) if len(s) > 1 else float('nan')
print(f'SUMMARY {rover}: {"FELL at %.1f s" % fell if fell is not None else "no fall"} in {T:.0f} sim s, path '
      f'{np.sum(np.linalg.norm(np.diff(R[::25, 1:3], axis=0), axis=1)):.1f} m, max tilt {R[:, 5].max():.1f} deg; '
      + ', '.join(f'{k} {rate(s):.1f} Hz (largest gap {gap(s):.0f} ms)' for k, s in stamps.items()))
if out:
    np.savetxt(out, R, delimiter=',', header='t,x,y,z,yaw,tilt_deg', fmt='%.4f')
