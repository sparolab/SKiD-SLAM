#!/usr/bin/env python3
"""Per-robot estimator input bag: closed-loop cloud filter + start gate, GT-free.

usage: prep.py RAW_BAG ROBOT OUT_BAG [--imu-topic /robotN/imu/data]
Start gate = fastlio_cloud_filter's: the first continuous 1 s of IMU with gyro norm < 0.05 rad/s, specific force
> 1 m/s^2 and |mean specific force| within 0.5 of 9.81, no gap > 0.05 s, at least 3 s after the robot's first scan
(stand-in for the spawner's ready flag + 3 s settle). Everything from that IMU stamp on is written:
  /imu     sensor_msgs/Imu, unchanged
  /points  PointXYZI in the level LiDAR/IMU frame (filter in cloud_io.filtered), original header stamp
Prints the start stamp. No GT is read.
"""
import argparse, os, sys
import rosbag, rospy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from lio_common import SENSOR
from cloud_io import filtered, make_cloud


def gate(bag, imu_topic, cloud_topic):
    first_cloud = None
    win = []
    last = None
    with rosbag.Bag(bag) as b:
        for top, m, _ in b.read_messages(topics=[imu_topic, cloud_topic]):
            if top == cloud_topic:
                if first_cloud is None:
                    first_cloud = m.header.stamp.to_sec()
                continue
            t = m.header.stamp.to_sec()
            a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            g = np.linalg.norm([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
            if first_cloud is None or t < first_cloud + 3.0:
                last = t; continue
            if last is not None and t - last > 0.05:
                win = []
            last = t
            if g > 0.05 or np.linalg.norm(a) < 1.0:
                win = []; continue
            win.append((t, a, g))
            while len(win) > 1 and t - win[1][0] >= 1.0:
                win.pop(0)
            if len(win) >= 20 and t - win[0][0] >= 1.0:
                A = np.array([w[1] for w in win]); G = np.array([w[2] for w in win])
                if abs(np.linalg.norm(A.sum(0)) / len(win) - 9.81) <= 0.5 and G.mean() <= 0.05:
                    return t
                win = []
    raise SystemExit("no stationary start interval found")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw"); ap.add_argument("robot"); ap.add_argument("out"); ap.add_argument("--imu-topic")
    a = ap.parse_args()
    r = a.robot; sensor = SENSOR[r]
    imu_topic = a.imu_topic or "/%s/imu/data" % r; cloud_topic = "/%s/velodyne_points" % r
    t0 = gate(a.raw, imu_topic, cloud_topic)
    print("start %.3f" % t0)
    n_c = n_i = 0
    with rosbag.Bag(a.raw) as b, rosbag.Bag(a.out, "w") as o:
        for top, m, t in b.read_messages(topics=[imu_topic, cloud_topic]):
            st = m.header.stamp
            if st.to_sec() < t0:
                continue
            if top == imu_topic:
                o.write("/imu", m, st); n_i += 1
            else:
                pts, inten = filtered(m, r, sensor)
                o.write("/points", make_cloud(st, "%s/velodyne" % r, pts, inten), st); n_c += 1
    print("wrote %d scans, %d imu" % (n_c, n_i))
    open(a.out + ".start", "w").write("%.6f\n" % t0)


if __name__ == "__main__":
    main()
