#!/usr/bin/env python3
"""DIAGNOSIS ONLY: replace a prep bag's /imu by an IMU differenced from the recorded GT pose of the IMU frame.

usage: gt_imu_diag.py RAW_BAG ROBOT PREP_BAG OUT_BAG [--h 0.01]
At every original IMU stamp t: gyro = log(R(t-h)^T R(t+h)) / 2h (body axes), specific force
= R(t)^T ((p(t+h) - 2 p(t) + p(t-h)) / h^2 + (0, 0, 9.8)) with world gravity 9.8 (campus world). p, R = GT pose of the
IMU frame (body pose * mount, lio_common). /points are copied unchanged. Used only to tell a view-limited drift from an
IMU-caused one; never for runs.
"""
import argparse, os, sys
import numpy as np
import rosbag
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import load_gt, gt_lidar, interp_pose, log_so3

ap = argparse.ArgumentParser()
ap.add_argument("raw"); ap.add_argument("robot"); ap.add_argument("prep"); ap.add_argument("out")
ap.add_argument("--h", type=float, default=0.01)
a = ap.parse_args()
tg, pL, R = gt_lidar(load_gt(a.raw, a.robot), a.robot)
h = a.h
with rosbag.Bag(a.prep) as b, rosbag.Bag(a.out, "w") as o:
    msgs = list(b.read_messages())
    ti = np.array([m.header.stamp.to_sec() for top, m, _ in msgs if top == "/imu"])
    okm, p0, R0 = interp_pose(tg, pL, R, ti - h)
    ok0, p1, R1 = interp_pose(tg, pL, R, ti)
    okp, p2, R2 = interp_pose(tg, pL, R, ti + h)
    ok = okm & ok0 & okp
    # interp_pose returns only valid rows: rebuild full-length arrays
    def full(okx, arr):
        out = np.full((len(ti),) + arr.shape[1:], np.nan); out[okx] = arr; return out
    p0, R0, p1, R1, p2, R2 = full(okm, p0), full(okm, R0), full(ok0, p1), full(ok0, R1), full(okp, p2), full(okp, R2)
    gyro = np.full((len(ti), 3), np.nan); acc = np.full((len(ti), 3), np.nan)
    gyro[ok] = log_so3(np.einsum("nji,njk->nik", R0[ok], R2[ok])) / (2 * h)
    aw = (p2[ok] - 2 * p1[ok] + p0[ok]) / h ** 2 + np.array([0, 0, 9.8])
    acc[ok] = np.einsum("nji,nj->ni", R1[ok], aw)
    k = 0; n = 0
    for top, m, t in msgs:
        if top == "/imu":
            if ok[k]:
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro[k]
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc[k]
                o.write(top, m, t); n += 1
            k += 1
        else:
            o.write(top, m, t)
print("wrote %d GT-derived IMU samples of %d" % (n, len(ti)))
