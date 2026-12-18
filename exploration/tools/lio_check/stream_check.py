#!/usr/bin/env python3
"""Run-validity check for closed-loop LIO runs (evaluation only, read-only subscriber; GT is not touched).

usage (inside the run's container, ROS_MASTER_URI of the run, use_sim_time from the master):
  stream_check.py OUT.jsonl [--robots robot1,robot2,robot3]
Subscribes as rospy.AnyMsg (no deserialisation, only the std_msgs/Header at the start of the buffer) to, per robot:
  /<r>/velodyne_points (raw LiDAR), /<r>/fastlio/points (gated FAST-LIO input), /<r>/imu/data (raw IMU),
  /<r>/fastlio/odometry (one per scan FAST-LIO processed).
Every 10 s of wall time it appends one line per topic: count, median period, max stamp gap (sim s), gaps above
1.5 x the median period ("lost"), and lateness = sim receipt time - header stamp (max, p99; "late" = > 1 scan period).
"""
import argparse, json, struct, threading, time
import numpy as np
import rospy

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("--robots", default="robot1,robot2,robot3")
ap.add_argument("--raw", help="also write every (stamp, sim receipt) per topic to this .npz at each interval")
a, _ = ap.parse_known_args()
rospy.init_node("lio_stream_check", anonymous=True, disable_signals=True)
TOPICS = []
for r in a.robots.split(","):
    TOPICS += ["/%s/velodyne_points" % r, "/%s/fastlio/points" % r, "/%s/imu/data" % r, "/%s/fastlio/odometry" % r,
               "/%s/fastlio/cloud_registered" % r]   # registered scans (aerial_sensor_bridge / plio_dense_cloud output)
data = {t: [] for t in TOPICS}   # (stamp, receipt)
lock = threading.Lock()


def cb(topic):
    def f(m):
        now = rospy.get_rostime().to_sec()
        _, s, ns = struct.unpack_from("<III", m._buff, 0)
        with lock:
            data[topic].append((s + ns * 1e-9, now))
    return f


subs = [rospy.Subscriber(t, rospy.AnyMsg, cb(t), queue_size=2000, tcp_nodelay=True) for t in TOPICS]
out = open(a.out, "a")
while not rospy.is_shutdown():
    time.sleep(10)
    with lock:
        snap = {t: np.array(v) for t, v in data.items()}
    row = {"wall": time.time(), "sim": rospy.get_rostime().to_sec(), "topics": {}}
    for t, v in snap.items():
        if len(v) < 3:
            row["topics"][t] = {"n": int(len(v))}; continue
        st = np.sort(v[:, 0]); d = np.diff(st); med = float(np.median(d)); late = v[:, 1] - v[:, 0]
        row["topics"][t] = dict(n=int(len(v)), period=med, max_gap=float(d.max()), lost=int((d > 1.5 * med).sum()),
                                lost_scans_est=int(np.round(np.clip(d / med - 1, 0, None)[d > 1.5 * med].sum())),
                                late_max=float(late.max()), late_p99=float(np.percentile(late, 99)),
                                late_n=int((late > med).sum()), dup=int((d == 0).sum()))
    out.write(json.dumps(row) + "\n"); out.flush()
    if a.raw:
        np.savez_compressed(a.raw + ".tmp.npz", **{t.strip("/").replace("/", "__"): v for t, v in snap.items()})
        __import__("os").replace(a.raw + ".tmp.npz", a.raw)
