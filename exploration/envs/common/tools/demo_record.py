#!/usr/bin/env python3
"""Recorder for the README demo video:
python3 demo_record.py OUT.npz MAP_TOPIC PATH_TOPIC ODOM_TOPIC [HZ]
Saves, at HZ (sim time, default 1), CUTE's travel map (elevation + traversability, float16) with its geometry, the
latest planned path and the rover pose (10 Hz) to OUT.npz. Writes every 60 s and on SIGINT."""
import signal, sys, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path

argv = remove_ros_args(sys.argv)
out, map_t, path_t, odom_t = argv[1:5]
hz = float(argv[5]) if len(argv) > 5 else 1.0
rclpy.init()
n = Node('demo_record', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
maps, info, poses, paths, path = [], [], [], [], [None]
stamp = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec


def grid(m, name):
    a = m.data[m.layers.index(name)]
    nx, ny = a.layout.dim[0].size, a.layout.dim[1].size
    return np.array(a.data, np.float32).reshape(ny, nx) if a.layout.dim[0].label == 'column_index' \
        else np.array(a.data, np.float32).reshape(nx, ny).T


def on_map(m):
    t = n.get_clock().now().nanoseconds * 1e-9   # the travel map's own stamp does not always advance
    if info and t - info[-1][0] < 1.0 / hz:
        return
    lay = ['elevation', 'traversability']
    if any(l not in m.layers for l in lay):
        return
    maps.append(np.stack([grid(m, l) for l in lay]).astype(np.float16))
    p = m.info.pose.position
    info.append((t, m.info.resolution, p.x, p.y, m.info.length_x, m.info.length_y))
    paths.append(path[0] if path[0] is not None else np.zeros((0, 3), np.float32))


def on_path(m):
    path[0] = np.array([[q.pose.position.x, q.pose.position.y, q.pose.position.z] for q in m.poses], np.float32)


def on_odom(m):
    t = n.get_clock().now().nanoseconds * 1e-9
    if poses and t - poses[-1][0] < 0.1:
        return
    p, q = m.pose.pose.position, m.pose.pose.orientation
    poses.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))


def save(*_):
    d = {'info': np.array(info), 'pose': np.array(poses)}
    for i, (a, b) in enumerate(zip(maps, paths)):
        d[f'map_{i}'], d[f'path_{i}'] = a, b
    np.savez_compressed(out, **d)
    n.get_logger().info(f'{len(maps)} maps, {len(poses)} poses -> {out}')


n.create_subscription(GridMap, map_t, on_map, 1)
n.create_subscription(Path, path_t, on_path, 1)
n.create_subscription(Odometry, odom_t, on_odom, qos_profile_sensor_data)
n.create_timer(60.0, save)
signal.signal(signal.SIGINT, lambda *_: (save(), sys.exit(0)))
rclpy.spin(n)
