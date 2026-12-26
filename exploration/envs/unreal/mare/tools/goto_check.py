#!/usr/bin/env python3
"""Sends robot 1 (cute_mare.launch.py role:=inspect: goto.py, no planner) to points one after the other and measures with ground truth:
  goto_check.py ROCKS.npz OUT.csv X,Y,YAW_DEG [X,Y,YAW_DEG ...]      points in the frame of /odom; ROCKS from tools/rocks_truth.py
Per point: goto.py's end state, true distance and heading error there, way, largest tilt, odometry error, and the smallest distance
of the robot's centre from the outline of a true rock of MIN_ROCK m or more. OUT.csv: t, x, y, z, tilt [deg], point no."""
import json
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

LIMIT_S, MIN_ROCK, ARRIVE, KEEP = 240.0, 0.25, 1.0, 0.5


def outline_distance(p, h):
    """Distance of the points p from the convex outline h (0 inside)."""
    a, v = h, np.roll(h, -1, 0) - h
    d = p[:, None] - a[None]
    cross = v[:, 0] * d[..., 1] - v[:, 1] * d[..., 0]
    u = np.clip((d * v).sum(-1) / np.maximum((v ** 2).sum(1), 1e-12), 0, 1)
    out = np.linalg.norm(d - u[..., None] * v, axis=-1).min(1)
    return np.where((cross >= 0).all(1) | (cross <= 0).all(1), 0.0, out)


def main(rocks, out, *points):
    points = [tuple(float(v) for v in p.split(',')) for p in points]
    Z = dict(np.load(rocks))
    height, ends = Z['zmax'] - Z['ground_z'], np.cumsum(Z['hull_n'])
    rclpy.init()
    n = rclpy.create_node('goto_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    true, status, fell, state, err = [], [], [], {'gt': None, 'est': None}, []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_true(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        true.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, tilt, yaw))

    def on_est(m):
        t, p = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position
        near = min(true[-60:], key=lambda r: abs(r[0] - t), default=None)
        if near is not None and abs(near[0] - t) < 0.02 and state['gt'] is not None:
            err.append((t, math.hypot(p.x - near[1] + state['gt'][0], p.y - near[2] + state['gt'][1])))

    def on_origin(m):      # gt_odom is /odom with the origin at the start: their difference is the origin
        t, p = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position
        near = next((r for r in true[-60:] if abs(r[0] - t) < 1e-4), None)
        if state['gt'] is None and near is not None:
            state['gt'] = (near[1] - p.x, near[2] - p.y)

    n.create_subscription(Odometry, '/odom', on_true, 50)
    n.create_subscription(Odometry, '/explore/gt_odom', on_origin, 50)
    n.create_subscription(Odometry, '/explore/odom', on_est, 50)
    n.create_subscription(Bool, '/fallen', lambda m: m.data and not fell and fell.append(true[-1][0] if true else 0.0), latched)
    n.create_subscription(String, '/explore/goto_status', lambda m: status.append(json.loads(m.data)), latched)
    pub = n.create_publisher(PoseStamped, '/explore/goal', 1)
    spin = lambda: rclpy.spin_once(n, timeout_sec=0.2)
    while state['gt'] is None or not err or pub.get_subscription_count() == 0:
        spin()
    ox, oy = state['gt']
    print('origin %.2f %.2f' % (ox, oy), flush=True)
    good, rows = 0, []
    for k, (x, y, yaw) in enumerate(points, 1):
        a = math.radians(yaw)
        m = PoseStamped()
        m.header.frame_id = 'world'
        m.pose.position.x, m.pose.position.y = x - ox, y - oy
        m.pose.orientation.z, m.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        first, t0, e0 = len(true), true[-1][0], len(err)
        status.clear()
        pub.publish(m)
        while true[-1][0] - t0 < LIMIT_S and not fell and not (status and status[-1]['state'] in ('arrived', 'failed')):
            spin()
        P = np.array(true[first:]).reshape(-1, 6)
        rows += [(*r[:5], k) for r in P.tolist()]
        c = P[:, 1:3]
        lo, hi = c.min(0) - 5, c.max(0) + 5
        near = min(((float(outline_distance(c[::3], Z['hull_xy'][ends[i] - Z['hull_n'][i]:ends[i]]).min()), i) for i in
                    np.where((height >= MIN_ROCK) & ((Z['cent'] > lo) & (Z['cent'] < hi)).all(1))[0]), default=(math.inf, 0))
        off, turn = math.hypot(c[-1, 0] - x, c[-1, 1] - y), abs(math.degrees(math.remainder(P[-1, 5] - a, 2 * math.pi)))
        end = 'FELL' if fell else (status[-1]['state'] + ' ' + status[-1]['reason']).strip() if status else 'no answer'
        ok = end == 'arrived' and off <= ARRIVE and near[0] >= KEEP
        good += ok
        print('GOTO %d: %s after %.0f s, truly %.2f m and %.0f deg off, way %.1f m, largest tilt %.1f deg, odometry error up to %.2f m, '
              'nearest true rock >= %.2f m: %.2f m (%.2f m high) -> %s' % (
                  k, end, P[-1, 0] - t0, off, turn, np.hypot(*np.diff(c[::3], axis=0).T).sum(), P[:, 4].max(),
                  max((e for _, e in err[e0:]), default=math.nan), MIN_ROCK, near[0], height[near[1]], 'ok' if ok else 'NOT OK'), flush=True)
        if fell:
            break
    np.savetxt(out, rows, fmt='%.3f', delimiter=',')
    print('GOTO SUMMARY %d of %d, %s: %s' % (good, len(points), 'FELL' if fell else 'no fall', 'PASS' if good == len(points) else 'FAIL'), flush=True)


if __name__ == '__main__':
    main(*sys.argv[1:])
