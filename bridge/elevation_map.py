#!/usr/bin/env python3
"""Elevation map for GBPlanner ground mode on MarsLab.

LiDAR points (world frame) go into a fixed global grid; each cell keeps the mean z of
its points (ground; MarsLab has no overhangs). The minimum underestimates ground on
slopes, which puts GBPlanner's collision box into the terrain. A window around the rover is
published at 2 Hz as grid_map layer 'elevation' on /elevation_map."""
import numpy as np, rospy, tf2_ros
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from tf.transformations import quaternion_matrix
rospy.init_node('marslab_elevation')
RES, HALF, EXT = rospy.get_param('~res', 0.5), rospy.get_param('~half_size', 40.0), rospy.get_param('~extent', 300.0)
WORLD, MAXR = rospy.get_param('~world_frame', 'world'), rospy.get_param('~max_range', 40.0)
N = int(2 * EXT / RES)   # global grid, cell (0,0) at (-EXT,-EXT)
SUM = np.zeros((N, N), np.float64); CNT = np.zeros((N, N), np.int32)
G = np.full((N, N), np.inf, np.float32)   # footprint fill for cells never measured
buf = tf2_ros.Buffer(rospy.Duration(30)); tf2_ros.TransformListener(buf)
def on_pc(m):
    try: tr = buf.lookup_transform(WORLD, m.header.frame_id, m.header.stamp, rospy.Duration(0.5))
    except Exception as e: rospy.logwarn_throttle(5, 'tf: %s', e); return
    q, t = tr.transform.rotation, tr.transform.translation
    a = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(np.float64)
    a = a[np.isfinite(a).all(1) & (np.hypot(a[:, 0], a[:, 1]) < MAXR)]
    w = a @ quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3].T + [t.x, t.y, t.z]
    ij = np.floor((w[:, :2] + EXT) / RES).astype(np.int64)
    ok = (ij >= 0).all(1) & (ij < N).all(1)
    np.add.at(SUM, (ij[ok, 0], ij[ok, 1]), w[ok, 2]); np.add.at(CNT, (ij[ok, 0], ij[ok, 1]), 1)
rospy.Subscriber('/input_pointcloud', PointCloud2, on_pc, queue_size=1, buff_size=1 << 24)
pose = [0.0, 0.0]
FOOT_R, BASE_H = rospy.get_param('~footprint_radius', 2.5), rospy.get_param('~base_height', 0.05)
def on_odom(o):
    # The LiDAR never sees the ground under the rover; the rover stands on it, so that is ground.
    p = o.pose.pose.position; pose[0], pose[1] = p.x, p.y
    ci, cj, k = int((p.x + EXT) / RES), int((p.y + EXT) / RES), int(FOOT_R / RES)
    ii, jj = np.mgrid[ci - k:ci + k + 1, cj - k:cj + k + 1]
    ok = ((ii - ci) ** 2 + (jj - cj) ** 2 <= k * k) & (ii >= 0) & (jj >= 0) & (ii < N) & (jj < N)
    G[ii[ok], jj[ok]] = np.where(np.isfinite(G[ii[ok], jj[ok]]), G[ii[ok], jj[ok]], p.z - BASE_H)
rospy.Subscriber('/gt_odom', Odometry, on_odom)
def fill_holes(E, iters=3):
    # Fill isolated empty cells with the mean of valid 8-neighbours (LiDAR rings leave gaps).
    for _ in range(iters):
        v = np.isfinite(E); Z = np.where(v, E, 0.0)
        P = np.pad(Z, 1); W = np.pad(v.astype(np.float32), 1)
        s = sum(P[1 + di:P.shape[0] - 1 + di, 1 + dj:P.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
        c = sum(W[1 + di:W.shape[0] - 1 + di, 1 + dj:W.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
        fill = ~v & (c >= 2); E[fill] = s[fill] / c[fill]
    return E
pub = rospy.Publisher('/elevation_map', GridMap, queue_size=1, latch=True)
n = int(2 * HALF / RES)
r = rospy.Rate(2)
while not rospy.is_shutdown():
    r.sleep()
    cx, cy = (np.round(np.array(pose) / RES) * RES).tolist()
    i0, j0 = int(round((cx - HALF + EXT) / RES)), int(round((cy - HALF + EXT) / RES))
    E = np.full((n, n), np.nan, np.float32)
    a0, b0, a1, b1 = max(i0, 0), max(j0, 0), min(i0 + n, N), min(j0 + n, N)
    c = CNT[a0:a1, b0:b1]
    E[a0 - i0:a1 - i0, b0 - j0:b1 - j0] = np.where(c > 0, SUM[a0:a1, b0:b1] / np.maximum(c, 1), G[a0:a1, b0:b1])
    E[~np.isfinite(E)] = np.nan
    E = fill_holes(E)
    g = GridMap(); g.info.header.stamp, g.info.header.frame_id = rospy.Time.now(), WORLD
    g.info.resolution, g.info.length_x, g.info.length_y = RES, n * RES, n * RES
    g.info.pose.position.x, g.info.pose.position.y, g.info.pose.orientation.w = cx, cy, 1.0
    g.layers, g.basic_layers = ['elevation'], ['elevation']
    D = E[::-1, ::-1]   # grid_map index (0,0) is the +x,+y corner
    arr = Float32MultiArray()
    arr.layout.dim = [MultiArrayDimension(label='column_index', size=n, stride=n * n),
                      MultiArrayDimension(label='row_index', size=n, stride=n)]
    arr.data = D.T.ravel().tolist()   # column-major
    g.data = [arr]; pub.publish(g)
