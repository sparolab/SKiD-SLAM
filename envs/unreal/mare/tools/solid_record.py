#!/usr/bin/env python3
"""Records what is needed to check SOLiD's loop closures on MARE: python3 solid_record.py OUT.npz SIM_S
GNC /odom (ground truth, base_link), /fastlio/odometry, /solid/odometry (both base_link in the estimator frame) and
the verified /solid/loop_candidates (query / match stamps, relative_pose = query keyframe in the match keyframe)."""
import sys
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from solid_ros.msg import LoopCandidate

OUT, SIM_S = sys.argv[1], float(sys.argv[2])
rclpy.init()
n = rclpy.create_node('solid_record', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
st = lambda s: s.sec + 1e-9 * s.nanosec
pose = lambda p: [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
D = {'gt': [], 'fastlio': [], 'solid': [], 'loops': []}
n.create_subscription(Odometry, '/odom', lambda m: D['gt'].append([st(m.header.stamp)] + pose(m.pose.pose)), 50)
n.create_subscription(Odometry, '/fastlio/odometry', lambda m: D['fastlio'].append([st(m.header.stamp)] + pose(m.pose.pose)), qos_profile_sensor_data)
n.create_subscription(Odometry, '/solid/odometry', lambda m: D['solid'].append([st(m.header.stamp)] + pose(m.pose.pose)), qos_profile_sensor_data)
n.create_subscription(LoopCandidate, '/solid/loop_candidates', lambda m: D['loops'].append(
    [st(m.header.stamp), st(m.match_stamp), m.query_id, m.match_id, m.score, m.yaw, float(m.verified),
     n.get_clock().now().nanoseconds * 1e-9] + pose(m.relative_pose) + pose(m.query_pose) + pose(m.match_pose)), 100)
clock = lambda: n.get_clock().now().nanoseconds * 1e-9
while rclpy.ok() and clock() == 0:
    rclpy.spin_once(n, timeout_sec=0.1)
t0 = clock()
while rclpy.ok() and clock() - t0 < SIM_S:
    rclpy.spin_once(n, timeout_sec=0.1)
np.savez(OUT, **{k: np.array(v) for k, v in D.items()})
print('saved', OUT, {k: len(v) for k, v in D.items()})
