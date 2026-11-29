#!/usr/bin/env python3
"""Offline elevation map (same algorithm as nodes/elevation_map.py) from a ROS 2 input bag,
evaluated at the rover's final pose. Saves the published window + pose for the planner test.
Usage: make_elevation.py <ros2 bag dir> <out.npz>   (needs the `rosbags` package)"""
import sys
import numpy as np
from rosbags.highlevel import AnyReader
from pathlib import Path

RES, HALF, EXT, MAXR, FOOT_R, BASE_H = 0.5, 40.0, 300.0, 40.0, 2.5, 0.05
LIDAR = np.array([0.45, 0.25, 2.2])
N = int(2 * EXT / RES)
SUM = np.zeros((N, N)); CNT = np.zeros((N, N), np.int32); G = np.full((N, N), np.inf, np.float32)


def qmat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


poses = []   # (t, pos, R)
with AnyReader([Path(sys.argv[1])]) as r:
    for con, t, raw in r.messages(connections=[c for c in r.connections if c.topic in ('/gt_odom', '/input_pointcloud')]):
        m = r.deserialize(raw, con.msgtype)
        st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if con.topic == '/gt_odom':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            poses.append((st, np.array([p.x, p.y, p.z]), qmat(q.x, q.y, q.z, q.w)))
            ci, cj, k = int((p.x + EXT) / RES), int((p.y + EXT) / RES), int(FOOT_R / RES)
            ii, jj = np.mgrid[ci - k:ci + k + 1, cj - k:cj + k + 1]
            ok = (ii - ci) ** 2 + (jj - cj) ** 2 <= k * k
            G[ii[ok], jj[ok]] = np.where(np.isfinite(G[ii[ok], jj[ok]]), G[ii[ok], jj[ok]], p.z - BASE_H)
        elif poses:
            # pose at (or just before) the cloud stamp, as the TF lookup in the node
            tp = min(poses[-50:], key=lambda e: abs(e[0] - st))
            a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(np.float64)
            a = a[np.isfinite(a).all(1) & (np.hypot(a[:, 0], a[:, 1]) < MAXR)]
            w = (a + LIDAR) @ tp[2].T + tp[1]
            ij = np.floor((w[:, :2] + EXT) / RES).astype(np.int64)
            ok = (ij >= 0).all(1) & (ij < N).all(1)
            np.add.at(SUM, (ij[ok, 0], ij[ok, 1]), w[ok, 2]); np.add.at(CNT, (ij[ok, 0], ij[ok, 1]), 1)

t, pos, Rm = poses[-1]
n = int(2 * HALF / RES)
cx, cy = (np.round(pos[:2] / RES) * RES).tolist()
i0, j0 = int(round((cx - HALF + EXT) / RES)), int(round((cy - HALF + EXT) / RES))
E = np.full((n, n), np.nan, np.float32)
c = CNT[i0:i0 + n, j0:j0 + n]
E[:] = np.where(c > 0, SUM[i0:i0 + n, j0:j0 + n] / np.maximum(c, 1), G[i0:i0 + n, j0:j0 + n])
E[~np.isfinite(E)] = np.nan
for _ in range(3):
    v = np.isfinite(E); Z = np.where(v, E, 0.0); P = np.pad(Z, 1); W = np.pad(v.astype(np.float32), 1)
    s = sum(P[1 + di:P.shape[0] - 1 + di, 1 + dj:P.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
    k = sum(W[1 + di:W.shape[0] - 1 + di, 1 + dj:W.shape[1] - 1 + dj] for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
    f = ~v & (k >= 2); E[f] = s[f] / k[f]
w_ = float(np.sqrt(max(0.0, 1 + Rm[0, 0] + Rm[1, 1] + Rm[2, 2])) / 2)
quat = [(Rm[2, 1] - Rm[1, 2]) / (4 * w_), (Rm[0, 2] - Rm[2, 0]) / (4 * w_), (Rm[1, 0] - Rm[0, 1]) / (4 * w_), w_]
np.savez(sys.argv[2], E=E, cx=cx, cy=cy, res=RES, pos=pos, quat=np.array(quat))
print('final pose', pos.round(2), 'elevation valid', int(np.isfinite(E).sum()), 'of', E.size)
