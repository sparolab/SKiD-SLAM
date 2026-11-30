#!/usr/bin/env python3
"""Records an exploration run, every environment: python3 explore_check.py SIM_S OUT.csv NS. Reads the stack's
/NS/gt_odom (ground truth) and /NS/odom (what the robot uses), which the environment's adapter publishes in one world
frame; every 30 sim s and at the end: ground-truth travel, farthest distance from the start, robot-odometry error
against ground truth, tilt. scripts/explore.sh runs one per rover."""
import math
import sys
import numpy as np
import rclpy
from nav_msgs.msg import Odometry

SIM_S = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
OUT = sys.argv[2] if len(sys.argv) > 2 else None
NS = sys.argv[3].strip('/').strip('.')   # the stack's namespace (rover1_explore, explore, ...; '.' for none)
P = '/' + NS if NS else ''
rclpy.init()
n = rclpy.create_node('explore_check_' + (NS or 'root'), parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
S = {'gt': None, 'start': None, 'odom': None, 'path': 0.0, 'far': 0.0, 'tilt': 0.0, 'rows': []}


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


def on_gt(m):
    p = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
    if S['gt'] is not None:
        S['path'] += float(np.linalg.norm(p - S['gt']))
    else:
        S['start'] = p
    S['gt'] = p
    S['far'] = max(S['far'], float(np.linalg.norm(p[:2] - S['start'][:2])))
    S['tilt'] = max(S['tilt'], tilt(m.pose.pose.orientation))


n.create_subscription(Odometry, P + '/gt_odom', on_gt, 20)
n.create_subscription(Odometry, P + '/odom', lambda m: S.__setitem__('odom', np.array(
    [m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])), 20)
clock = lambda: n.get_clock().now().nanoseconds * 1e-9
while rclpy.ok() and (S['gt'] is None or clock() == 0):
    rclpy.spin_once(n, timeout_sec=0.1)
t0, nxt = clock(), 30.0
while rclpy.ok() and clock() - t0 < SIM_S:
    rclpy.spin_once(n, timeout_sec=0.1)
    t = clock() - t0
    err = float(np.linalg.norm(S['odom'] - S['gt'])) if S['odom'] is not None else float('nan')
    if S['rows'] and t - S['rows'][-1][0] < 0.5:
        continue
    S['rows'].append((t, *S['gt'], err, S['path']))
    if t >= nxt:
        nxt += 30.0
        print((NS or 'rover') + ' t %5.0f s  travel %6.2f m  farthest %5.2f m  odom err %.3f m  max tilt %4.1f deg' % (
            t, S['path'], S['far'], err, S['tilt']), flush=True)
R = np.array(S['rows'])
e = R[:, 4][np.isfinite(R[:, 4])]
print((NS or 'rover') + ' SUMMARY %.0f sim s: travel %.2f m, farthest %.2f m, odom err RMSE %.3f m (max %.3f), max tilt %.1f deg' % (
    R[-1, 0], S['path'], S['far'], math.sqrt(np.mean(e ** 2)) if len(e) else float('nan'),
    e.max() if len(e) else float('nan'), S['tilt']))
if OUT:
    np.savetxt(OUT, R, delimiter=',', header='t,gt_x,gt_y,gt_z,odom_err,travel', fmt='%.4f')
