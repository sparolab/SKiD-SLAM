#!/usr/bin/env python3
"""Drives the MARE rover along a fixed /cmd_vel pattern and compares an odometry estimate with ground truth.
  python3 odom_check.py [EST_TOPIC=fastlio/odometry] [OUT.csv]
Ground truth is GNC's /odom (Unreal's physics pose of base_link). The estimate (base_link in its own start frame) is
placed in the GT frame with the GT pose at its first message. Commands are rate-limited (see ACC_V). Prints every 10 sim s and a summary; OUT.csv gets
t, gt xyz, est xyz, error."""
import math
import sys
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

EST = sys.argv[1] if len(sys.argv) > 1 else 'fastlio/odometry'
OUT = sys.argv[2] if len(sys.argv) > 2 else None
# (sim seconds, v m/s, w rad/s): straight, left arc, straight, right arc, straight, turn in place, straight back
PLAN = [(20, 0.3, 0.0), (15, 0.25, 0.15), (20, 0.3, 0.0), (15, 0.25, -0.15), (15, 0.3, 0.0), (12, 0.0, 0.35), (25, 0.3, 0.0)]


def T(p):
    q = p.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return M


def yaw(M):
    return math.atan2(M[1, 0], M[0, 0])


st = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
rclpy.init()
n = rclpy.create_node('odom_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
gt, rows, S = [], [], {'A': None, 't0': None, 'path': 0.0, 'last': None, 'next': 10.0}


def on_gt(m):
    gt.append((st(m), T(m.pose.pose)))
    del gt[:-2000]
    p = gt[-1][1][:3, 3]
    if S['last'] is not None:
        S['path'] += float(np.linalg.norm(p - S['last']))
    S['last'] = p


def on_est(m):
    t = st(m)
    if not gt:
        return
    k = min(range(len(gt)), key=lambda i: abs(gt[i][0] - t))
    if abs(gt[k][0] - t) > 0.05:
        return
    G, E = gt[k][1], T(m.pose.pose)
    if S['A'] is None:
        S['A'], S['t0'] = G @ np.linalg.inv(E), t
    W = S['A'] @ E
    err = float(np.linalg.norm(W[:3, 3] - G[:3, 3]))
    dyaw = math.degrees((yaw(W) - yaw(G) + math.pi) % (2 * math.pi) - math.pi)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, G[2, 2]))))   # GT body z against world z
    rows.append((t - S['t0'], *G[:3, 3], *W[:3, 3], err, dyaw, tilt))
    if t - S['t0'] >= S['next']:
        S['next'] += 10.0
        print('t %5.1f s  path %6.2f m  pos err %.3f m (xy %.3f)  yaw err %5.2f deg  tilt %5.1f deg' % (
            t - S['t0'], S['path'], err, float(np.linalg.norm(W[:2, 3] - G[:2, 3])), dyaw, rows[-1][-1]), flush=True)


n.create_subscription(Odometry, '/odom', on_gt, 50)
n.create_subscription(Odometry, EST, on_est, qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/cmd_vel', 10)
clock = lambda: n.get_clock().now().nanoseconds * 1e-9

while rclpy.ok() and S['A'] is None:      # wait for the estimator
    rclpy.spin_once(n, timeout_sec=0.1)
# Commands are rate-limited: in lunar gravity a step from 0.3 m/s to 0 (or a sudden steering change) tips the
# rover over (seen twice, at the end of the plan and at an arc-to-straight switch).
ACC_V, ACC_W = 0.1, 0.2          # m/s^2, rad/s^2
cur = {'v': 0.0, 'w': 0.0, 't': clock()}


def drive(v, w, dur):
    end = clock() + dur
    while rclpy.ok() and clock() < end:
        now = clock(); dt = max(0.0, now - cur['t']); cur['t'] = now
        for k, target, acc in (('v', v, ACC_V), ('w', w, ACC_W)):
            cur[k] += max(-acc * dt, min(acc * dt, target - cur[k]))
        cmd = Twist(); cmd.linear.x, cmd.angular.z = cur['v'], cur['w']
        pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.05)


for dur, v, w in PLAN:
    drive(v, w, dur)
drive(0.0, 0.0, 5)

R = np.array(rows)
if len(R):
    xy = np.linalg.norm(R[:, 4:6] - R[:, 1:3], axis=1)
    print('SUMMARY %s: %.1f sim s, GT path %.2f m, %d poses, pos RMSE %.3f m (max %.3f), xy RMSE %.3f m, end err %.3f m '
          '(%.2f %% of path), end yaw err %.2f deg, max tilt %.1f deg' % (
              EST, R[-1, 0], S['path'], len(R), math.sqrt(np.mean(R[:, 7] ** 2)), R[:, 7].max(),
              math.sqrt(np.mean(xy ** 2)), R[-1, 7], 100 * R[-1, 7] / max(S['path'], 1e-6), R[-1, 8], R[:, 9].max()))
    if OUT:
        np.savetxt(OUT, R, delimiter=',', header='t,gt_x,gt_y,gt_z,est_x,est_y,est_z,err,yaw_err_deg,gt_tilt_deg', fmt='%.4f')
else:
    print('SUMMARY %s: no estimate matched ground truth' % EST)
