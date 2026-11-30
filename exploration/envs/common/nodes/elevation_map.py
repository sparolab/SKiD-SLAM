#!/usr/bin/env python3
"""Elevation map for GBPlanner ground mode (rclpy port of bridge/elevation_map.py, same algorithm)."""
import numpy as np, rclpy, tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from grid_map_msgs.msg import GridMap
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def quaternion_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0],
                     [0, 0, 0, 1]])
rclpy.init(); node = Node('marslab_elevation')
gp = lambda n, d: node.declare_parameter(n, d).value
RES, HALF, EXT = gp('res', 0.5), gp('half_size', 40.0), gp('extent', 300.0)
WORLD, MAXR = gp('world_frame', 'world'), gp('max_range', 40.0)
N = int(2 * EXT / RES)   # global grid, cell (0,0) at (-EXT,-EXT)
SUM = np.zeros((N, N), np.float64); CNT = np.zeros((N, N), np.int32)
G = np.full((N, N), np.inf, np.float32)   # footprint fill for cells never measured
# Clouds whose transform is not there yet are queued and retried by a timer, never waited on inside a callback (a
# blocking lookup on the single-threaded executor starved the listener and dropped every cloud in some runs). The
# listener runs on the node's own executor: with spin_thread=True a second executor spun this same node, and with
# several stacks starting together the node sometimes stalled for good in a futex wait (no map ever published: two MARE
# and two benchmark_lunar fleet runs).
buf = Buffer(); tfl = TransformListener(buf, node)
from collections import deque
pending = deque(maxlen=30); dropped = [0]
def on_pc(m):
    pending.append(m); drain()
def drain():
    while pending:
        m = pending[0]; st = Time.from_msg(m.header.stamp)
        if buf.can_transform(WORLD, m.header.frame_id, st):
            pending.popleft(); integrate(m, buf.lookup_transform(WORLD, m.header.frame_id, st))
        elif (node.get_clock().now() - st).nanoseconds > 2e9:   # transform never came: give up on it
            pending.popleft(); dropped[0] += 1
            node.get_logger().warn(f'no tf for a cloud within 2 s ({dropped[0]} dropped)', throttle_duration_sec=5.0)
        else:
            return
node.create_timer(0.05, drain)
def integrate(m, tr):
    q, t = tr.transform.rotation, tr.transform.translation
    a = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(np.float64)
    a = a[np.isfinite(a).all(1) & (np.hypot(a[:, 0], a[:, 1]) < MAXR)]
    w = a @ quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3].T + [t.x, t.y, t.z]
    ij = np.floor((w[:, :2] + EXT) / RES).astype(np.int64)
    ok = (ij >= 0).all(1) & (ij < N).all(1)
    np.add.at(SUM, (ij[ok, 0], ij[ok, 1]), w[ok, 2]); np.add.at(CNT, (ij[ok, 0], ij[ok, 1]), 1)
node.create_subscription(PointCloud2, 'input_pointcloud', on_pc, qos_profile_sensor_data)
pose = [0.0, 0.0]
FOOT_R, BASE_H = gp('footprint_radius', 2.5), gp('base_height', 0.05)
def on_odom(o):
    # The LiDAR never sees the ground under the rover; the rover stands on it, so that is ground.
    p = o.pose.pose.position; pose[0], pose[1] = p.x, p.y
    ci, cj, k = int((p.x + EXT) / RES), int((p.y + EXT) / RES), int(FOOT_R / RES)
    ii, jj = np.mgrid[ci - k:ci + k + 1, cj - k:cj + k + 1]
    ok = ((ii - ci) ** 2 + (jj - cj) ** 2 <= k * k) & (ii >= 0) & (jj >= 0) & (ii < N) & (jj < N)
    G[ii[ok], jj[ok]] = np.where(np.isfinite(G[ii[ok], jj[ok]]), G[ii[ok], jj[ok]], p.z - BASE_H)
node.create_subscription(Odometry, 'odom', on_odom, 10)
def fill_holes(E, iters=3):
    # Fill isolated empty cells with the mean of valid 8-neighbours (LiDAR rings leave gaps).
    for _ in range(iters):
        v = np.isfinite(E); Z = np.where(v, E, 0.0)
        P = np.pad(Z, 1); W = np.pad(v.astype(np.float32), 1)
        s = sum(P[1 + di:P.shape[0] - 1 + di, 1 + dj:P.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
        c = sum(W[1 + di:W.shape[0] - 1 + di, 1 + dj:W.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
        fill = ~v & (c >= 2); E[fill] = s[fill] / c[fill]
    return E
pub = node.create_publisher(GridMap, 'elevation_map', 1)
n = int(2 * HALF / RES)
def tick():
    cx, cy = (np.round(np.array(pose) / RES) * RES).tolist()
    i0, j0 = int(round((cx - HALF + EXT) / RES)), int(round((cy - HALF + EXT) / RES))
    E = np.full((n, n), np.nan, np.float32)
    a0, b0, a1, b1 = max(i0, 0), max(j0, 0), min(i0 + n, N), min(j0 + n, N)
    c = CNT[a0:a1, b0:b1]
    E[a0 - i0:a1 - i0, b0 - j0:b1 - j0] = np.where(c > 0, SUM[a0:a1, b0:b1] / np.maximum(c, 1), G[a0:a1, b0:b1])
    E[~np.isfinite(E)] = np.nan
    E = fill_holes(E)
    g = GridMap(); g.header.stamp, g.header.frame_id = node.get_clock().now().to_msg(), WORLD
    g.info.resolution, g.info.length_x, g.info.length_y = float(RES), float(n * RES), float(n * RES)
    g.info.pose.position.x, g.info.pose.position.y, g.info.pose.orientation.w = float(cx), float(cy), 1.0
    g.layers, g.basic_layers = ['elevation'], ['elevation']
    D = E[::-1, ::-1]   # grid_map index (0,0) is the +x,+y corner
    arr = Float32MultiArray()
    arr.layout.dim = [MultiArrayDimension(label='column_index', size=n, stride=n * n),
                      MultiArrayDimension(label='row_index', size=n, stride=n)]
    arr.data = D.T.ravel().astype(np.float32).tolist()   # column-major
    g.data = [arr]; pub.publish(g)

node.create_timer(0.5, tick)
rclpy.spin(node)
