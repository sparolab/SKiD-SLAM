#!/usr/bin/env python3
"""DIAGNOSIS ONLY: replace a prep bag's /imu by an IMU differenced from the recorded GT pose of the IMU frame.

usage: gt_imu_diag.py RAW_BAG ROBOT PREP_BAG OUT_BAG [--h 0.01] [--noise auto|none] [--seed N]
--noise auto adds the datasheet white noise of the robot's LiDAR built-in IMU plus a bias random walk (DATASHEET below);
no turn-on bias. Discrete white sigma = density * sqrt(rate); bias b_k+1 = b_k + walk * sqrt(dt) * N(0, 1).
At every original IMU stamp t: gyro = log(R(t-h)^T R(t+h)) / 2h (body axes), specific force
= R(t)^T ((p(t+h) - 2 p(t) + p(t-h)) / h^2 + (0, 0, 9.8)) with world gravity 9.8 (campus world). p, R = GT pose of the
IMU frame (body pose * mount, lio_common). /points are copied unchanged. Used only to tell a view-limited drift from an
IMU-caused one; never for runs.
"""
import argparse, os, sys
import numpy as np
import rosbag
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import load_gt, gt_lidar, interp_pose, log_so3, SENSOR

DPS, UG = np.pi / 180, 9.8e-6
# white-noise densities from each LiDAR's built-in IMU datasheet (gyro rad/s/sqrt(Hz), accel m/s^2/sqrt(Hz)).
# os1: InvenSense ICM-20948 (Ouster OS1 rev6 datasheet), DS-000189 v1.3: gyro 0.015 dps/rtHz, accel 230 ug/rtHz.
# avia: Bosch BMI088 (Livox Avia user manual), datasheet rev 1.3: gyro 0.014 dps/rtHz, accel 190 ug/rtHz (z, worst axis).
# mid360: TDK ICM-40609-D (Livox Mid-360 specs): gyro 4.5 mdps/rtHz, accel 100 ug/rtHz (TDK product table; DS-000330 not read).
# Bias random walk is not published for any of the three: one substitute for all, the EuRoC ADIS16448 Kalibr values
# (gyro 1.94e-5 rad/s^2/rtHz, accel 3.0e-3 m/s^3/rtHz); 300 s 1-sigma = 3.4e-4 rad/s, 0.05 m/s^2, already above the
# BMI088 flyer bias stability (2 deg/h, 30 ug). 10x gave 1 m/s^2 accel bias in 300 s (unphysical), so not used.
DATASHEET = {"os1": (0.015 * DPS, 230 * UG), "avia": (0.014 * DPS, 190 * UG), "mid360": (0.0045 * DPS, 100 * UG)}
WALK = (1.94e-5, 3.0e-3)

ap = argparse.ArgumentParser()
ap.add_argument("raw"); ap.add_argument("robot"); ap.add_argument("prep"); ap.add_argument("out")
ap.add_argument("--h", type=float, default=0.01)
ap.add_argument("--noise", default="none", choices=["none", "auto"])
ap.add_argument("--seed", type=int, default=0)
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
    if a.noise == "auto":
        rng = np.random.default_rng(a.seed)
        dt = np.median(np.diff(ti)); ng, na = DATASHEET[SENSOR[a.robot]]
        bg = np.cumsum(rng.standard_normal((len(ti), 3)) * WALK[0] * np.sqrt(dt), axis=0)
        ba = np.cumsum(rng.standard_normal((len(ti), 3)) * WALK[1] * np.sqrt(dt), axis=0)
        gyro += bg + rng.standard_normal((len(ti), 3)) * ng / np.sqrt(dt)
        acc += ba + rng.standard_normal((len(ti), 3)) * na / np.sqrt(dt)
        print("noise %s seed %d: rate %.0f Hz, white gyro %.2e rad/s accel %.2e m/s2, final bias gyro %s accel %s" % (
            SENSOR[a.robot], a.seed, 1 / dt, ng / np.sqrt(dt), na / np.sqrt(dt), np.round(bg[-1], 5), np.round(ba[-1], 4)))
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
