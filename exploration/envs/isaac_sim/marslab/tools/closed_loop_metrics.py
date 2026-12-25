#!/usr/bin/env python3
"""Closed-loop metric logger (ROS 2, MarsLab domain): GT travel over a fixed sim-time window.
python3 closed_loop_metrics.py <duration_sim_s> <out.json> [gt_topic, default /rover/GT_Trajectory]"""
import json, math, sys, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
T, out = float(sys.argv[1]), sys.argv[2]
topic = sys.argv[3] if len(sys.argv) > 3 else '/rover/GT_Trajectory'
rclpy.init(); n = Node('cl_metrics_' + topic.strip('/').split('/')[0]); st = {'t0': None, 'last': None, 'travel': 0.0, 'track': [], 'jumps': []}
def cb(m):
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec; p = m.pose.pose.position
    if st['t0'] is None: st['t0'] = t
    if st['last'] is not None:
        d = math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        if d > 1.0:   # a rover cannot move 1 m between GT messages: record, do not count
            st['jumps'].append((t, st['last'], (p.x, p.y, p.z)))
        else:
            st['travel'] += d
    st['last'] = (p.x, p.y)
    if not st['track'] or t - st['track'][-1][0] >= 1.0: st['track'].append((t, p.x, p.y))
n.create_subscription(Odometry, topic, cb, 50)
while rclpy.ok() and (st['t0'] is None or st['track'][-1][0] - st['t0'] < T): rclpy.spin_once(n, timeout_sec=1.0)
x0, y0 = st['track'][0][1:]; far = max(math.hypot(x - x0, y - y0) for _, x, y in st['track'])
json.dump({'sim_s': st['track'][-1][0] - st['t0'], 'travel_m': st['travel'], 'max_dist_from_start_m': far, 'track': st['track'], 'jumps': st['jumps']}, open(out, 'w'))
print(f"travel {st['travel']:.1f} m, farthest {far:.1f} m in {st['track'][-1][0] - st['t0']:.0f} sim s, GT jumps {len(st['jumps'])}")
