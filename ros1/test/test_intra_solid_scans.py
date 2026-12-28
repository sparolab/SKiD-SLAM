#!/usr/bin/env python3
"""skid_intra with descriptor solid makes a keyframe of the last ~solid_scans scans (default 1: one scan, as before). With ~own_thread and a
registration slower than the keyframes come, every keyframe is taken, only the newest waiting one with candidates is registered, and the others
are counted (candidate_given_up).
Own ROS master, no simulator.  usage: test_intra_solid_scans.py <skid_slam_skidIntra executable>"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

PORT = "15871"
os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:" + PORT
import rospy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402

RNG = np.random.default_rng(3)


def hall():
    """Points on the walls and pillars of a hall of 40 m x 24 m."""
    z = lambda n: RNG.uniform(-1.0, 1.4, n)
    n = 12000
    P = [np.c_[RNG.uniform(-10, 30, n), np.full(n, -12.0), z(n)], np.c_[RNG.uniform(-10, 30, n), np.full(n, 12.0), z(n)],
         np.c_[np.full(n, -10.0), RNG.uniform(-12, 12, n), z(n)], np.c_[np.full(n, 30.0), RNG.uniform(-12, 12, n), z(n)]]
    for x, y in ((3, 5), (9, -7), (14, 8), (21, -4), (25, 6)):
        a = RNG.uniform(0, 2 * np.pi, 2500)
        P.append(np.c_[x + np.cos(a), y + np.sin(a), z(2500)])
    return np.vstack(P).astype("<f4")


SLOW = """#!/usr/bin/env python3
import struct, sys, time
r = sys.stdin.buffer.read
while True:
    for _ in range(2):
        h = r(8)
        if len(h) < 8:
            sys.exit()
        r(12 * struct.unpack("<II", h)[0])
    time.sleep(0.7)
    sys.stdout.buffer.write(bytes(161))
    sys.stdout.buffer.flush()
"""


def run(node, scans, points, more=(), name=None):
    """Drives 14 m up the hall and the same way back, 95 points per scan (fewer than the 100 a keyframe needs): (the node's loops, its size line)."""
    out = tempfile.mkdtemp()
    name = name or "robot%d" % (2 if scans else 1)
    args = [node, "__name:=intra_" + name, "_robot:=" + name, "_descriptor:=solid", "_log_dir:=" + out, "_exclude_recent:=10"]
    p = subprocess.Popen(args + (["_solid_scans:=%d" % scans] if scans else []) + list(more), stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    got = []
    sub = rospy.Subscriber("/%s/skid_intra/odometry" % name, Odometry, got.append, queue_size=50, tcp_nodelay=True)
    po = rospy.Publisher("/%s/state_estimation" % name, Odometry, queue_size=50, tcp_nodelay=True)
    pc = rospy.Publisher("/%s/registered_scan" % name, PointCloud2, queue_size=50, tcp_nodelay=True)
    end = time.time() + 20
    while min(sub.get_num_connections(), po.get_num_connections(), pc.get_num_connections()) < 1 and time.time() < end:
        time.sleep(0.05)
    fields = [PointField(c, 4 * i, 7, 1) for i, c in enumerate("xyz")]
    X = np.r_[np.zeros(12), np.arange(0, 14, 0.1), np.arange(14, 0, -0.1)]
    for i, x in enumerate(X):
        o = Odometry()
        o.header.stamp = rospy.Time.from_sec(10 + 0.1 * i)
        o.pose.pose.position.x, o.pose.pose.orientation.w = x, 1
        n = len(got)
        end = time.time() + 60
        while len(got) <= n and time.time() < end:  # said again: the first one can come before the node listens
            po.publish(o)
            wait = time.time() + 1
            while len(got) <= n and time.time() < wait:
                time.sleep(0.001)
        assert len(got) > n, "the node does not answer"
        c = PointCloud2(header=o.header, height=1, fields=fields, point_step=12, is_dense=True)
        part = points[RNG.integers(0, len(points), 95)]
        c.width, c.row_step, c.data = len(part), 12 * len(part), part.tobytes()
        pc.publish(c)
        time.sleep(0.01)
    time.sleep(2)
    p.send_signal(signal.SIGINT)
    text = p.communicate(timeout=20)[0]
    with open(os.path.join(out, "intra_%s.jsonl" % name)) as f:
        loops = [json.loads(line) for line in f]
    return loops if more else [e for e in loops if e["event"] == "candidate"], [line for line in text.splitlines() if "a keyframe is made of" in line]


def main():
    core = subprocess.Popen(["roscore", "-p", PORT], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(3)
        rospy.init_node("test_intra_solid_scans", disable_signals=True)
        points = hall()
        one, said_one = run(sys.argv[1], 0, points)
        ten, said_ten = run(sys.argv[1], 10, points)
        good = lambda loops: sum(e["accepted"] for e in loops)
        print("one scan: %d candidates, %d accepted; ten scans: %d candidates, %d accepted" % (len(one), good(one), len(ten), good(ten)))
        assert "last 1 scan" in said_one[0] and "last 10 scan" in said_ten[0], (said_one, said_ten)
        assert not one and good(ten) >= 1
        child = os.path.join(tempfile.mkdtemp(), "slow")
        with open(child, "w") as f:
            f.write(SLOW)
        os.chmod(child, 0o755)
        slow, _ = run(sys.argv[1], 10, points, ["_own_thread:=true", "_registration:=kiss", "_kiss_register:=" + child, "_odom_consistency:=true"], "robot3")
        done, left = [e for e in slow if e["event"] == "candidate"], [e for e in slow if e["event"] == "candidate_given_up"]
        waited = max(e["since_came_ms"] for e in done if e["within_radius"])
        print("slow registration: %d registered, %d given up, longest delay %.0f ms, last keyframe with a candidate %d" % (
            len(done), len(left), waited, max(e["query"] for e in slow if "query" in e)))
        assert left and [e["given_up"] for e in left] == list(range(1, len(left) + 1)) and done[-1]["unanswered"] == 0
        assert waited < 2500 and len({e["query"] for e in done + left}) == len(done + left)
        assert all(e["kept_query"] > e["query"] for e in left) and max(e["query"] for e in done) >= max(e["query"] for e in ten) - 3
        print("ok")
    finally:
        core.terminate()


if __name__ == "__main__":
    main()
