#!/usr/bin/env python3
"""Saves the planner's maps when an exploration stalls:  python3 tools/stall_record.py OUT_PREFIX [NS]
Only listens (to /rosout, the odometry, the planned path and cmd_vel) until the robot is stuck: GBPlanner has found no
path twice in a row from the same place ("no path"), or the robot has moved less than 0.3 m in 20 sim s after the first
planned path ("no motion", e.g. pushing against a rock). Then it subscribes to the maps once, asks the planner node to
publish its TSDF (service ~/publish_map), and writes one OUT_PREFIX_stall<k>.npz per stalled place: reason, pose
(x y z yaw), ground truth, the last planned path, the last 60 s of poses and commands (t x y yaw v w), tsdf (index of
every observed voxel, distance, weight), elevation and travel maps. tools/stall_show.py repeats the planner's start box
check on it."""
import math
import sys
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Empty
from trajectory_msgs.msg import MultiDOFJointTrajectory
from voxblox_msgs.msg import Layer

argv = remove_ros_args(sys.argv)
out, ns = argv[1], argv[2].strip('/').strip('.') if len(argv) > 2 else ''
P = '/' + ns if ns else ''
rclpy.init()
n = rclpy.create_node('stall_record' + ('_' + ns if ns else ''))
S = {'odom': None, 'gt': None, 'fails': [], 'saved': [], 'busy': False, 'ref': None,
     'path': np.zeros((0, 4)), 'cmd': (0.0, 0.0), 'track': deque(maxlen=600)}   # ref: place and time of the last motion


def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return np.array([p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))])


def grid(m):
    d = {'grid_info': np.array([m.info.resolution, m.info.length_x, m.info.length_y, m.info.pose.position.x,
                                m.info.pose.position.y, m.outer_start_index, m.inner_start_index])}
    for name, a in zip(m.layers, m.data):
        d[name] = np.array(a.data, np.float32).reshape(a.layout.dim[0].size, a.layout.dim[1].size).T
    return d


def tsdf(m):
    v, idx, dist, wgt = m.voxels_per_side, [], [], []
    for b in m.blocks:
        a = np.array(b.data, np.uint32).reshape(-1, 3)
        f = a[:, :2].copy().view(np.float32)
        k = np.where(f[:, 1] > 1e-6)[0]          # observed
        idx.append(np.stack([b.x_index * v + k % v, b.y_index * v + k // v % v, b.z_index * v + k // (v * v)], 1))
        dist.append(f[k, 0]); wgt.append(f[k, 1])
    return {'tsdf_index': np.concatenate(idx).astype(np.int32), 'tsdf_distance': np.concatenate(dist),
            'tsdf_weight': np.concatenate(wgt), 'voxel_size': m.voxel_size}


def near(p):
    return np.linalg.norm(p[:2] - S['odom'][:2]) < 0.3


def save(reason):
    if S['busy'] or any(near(p) for p in S['saved']):
        return
    S['busy'] = True
    got, subs = {}, []
    for key, typ, topic in (('tsdf', Layer, f'{P}/gbplanner_node/tsdf_map_out'), ('elevation', GridMap, f'{P}/elevation_map'),
                            ('travel', GridMap, f'{P}/travel_map'), ('cloud', PointCloud2, f'{P}/input_pointcloud')):
        subs.append(n.create_subscription(typ, topic, lambda m, key=key: got.setdefault(key, m), 1))
    client = n.create_client(Empty, f'{P}/gbplanner_node/publish_map')
    state = {'t': 0, 'where': S['odom'], 'gt': S['gt']}

    def poll():
        state['t'] += 1
        if state['t'] % 10 == 2 and 'tsdf' not in got and client.service_is_ready():
            client.call_async(Empty.Request())
        if len(got) < 4 and state['t'] < 120:
            return
        timer.cancel()
        d = {'reason': reason, 'pose': state['where'], 'gt': state['gt'], 'path': S['path'],
             'track': np.array(S['track'])}
        if 'tsdf' in got:
            d.update(tsdf(got['tsdf']))
        for key in ('elevation', 'travel'):
            if key in got:
                d.update({f'{key}_{k}': v for k, v in grid(got[key]).items()})
        if 'cloud' in got:
            m = got['cloud']
            d['cloud'] = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
        path = f'{out}_stall{len(S["saved"]) + 1}.npz'
        np.savez_compressed(path, **d)
        print(f'{reason}: saved {path}: {sorted(got)}', flush=True)
        for s in subs:
            n.destroy_subscription(s)
        S['saved'].append(state['where'])
        S['busy'] = False
    timer = n.create_timer(0.5, poll)


def on_log(m):
    if m.name != (ns + '.' if ns else '') + 'gbplanner_node' or S['odom'] is None:
        return
    if 'Best path' in m.msg and S['ref'] is None:
        S['ref'] = (S['odom'], S['t'])
    if 'No feasible path' in m.msg:
        S['fails'] = [p for p in S['fails'] if near(p)] + [S['odom']]
        if len(S['fails']) >= 2:
            save('no path')


def on_odom(m):
    S['odom'], S['t'] = pose(m), m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    if not S['track'] or S['t'] - S['track'][-1][0] >= 0.1:
        S['track'].append((S['t'], *S['odom'][[0, 1, 3]], *S['cmd']))
    if S['ref'] is not None:
        if not near(S['ref'][0]):
            S['ref'] = (S['odom'], S['t'])
        elif S['t'] - S['ref'][1] > 20.0:
            save('no motion')


def on_path(m):
    t = [p.transforms[0] for p in m.points if p.transforms]
    S['path'] = np.array([(p.translation.x, p.translation.y, p.translation.z,
                           math.atan2(2 * (p.rotation.w * p.rotation.z + p.rotation.x * p.rotation.y),
                                      1 - 2 * (p.rotation.y ** 2 + p.rotation.z ** 2))) for p in t]).reshape(-1, 4)


n.create_subscription(MultiDOFJointTrajectory, P + '/gbp/trajectory', on_path, 5)
n.create_subscription(Twist, f'/{ns.removesuffix("_explore") or "rover"}/cmd_vel',
                      lambda m: S.__setitem__('cmd', (m.linear.x, m.angular.z)), 5)
n.create_subscription(Log, '/rosout', on_log, 100)
n.create_subscription(Odometry, P + '/odom', on_odom, 5)
n.create_subscription(Odometry, P + '/gt_odom', lambda m: S.__setitem__('gt', pose(m)), 5)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
