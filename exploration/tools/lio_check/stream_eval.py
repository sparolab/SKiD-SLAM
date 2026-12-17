#!/usr/bin/env python3
"""Validity of a FAST-LIO closed-loop run from stream_check.py output, two rules side by side, plus FAST-LIO throughput.

usage: stream_eval.py STREAMS.jsonl RAW.npz [--gate robot1=t,robot2=t,...] [--bag LIGHT_BAG]
(i)  literal rule (stream_report.py, cumulative from the checker start).
(ii) proposal to Hogyun: counted after each robot's still-gate; late = sim receipt - stamp beyond the same sensor's
     unloaded aFG0YA p99 (OS1 0.196 s, Avia 0.101 s, MID-360 0.151 s), at most 2 % of scans per robot; lost scans 0;
     IMU rule as fixed (no gap > 12 ms; 10-12 ms gap rate <= 2x ref 3/5/8 per 100 s, flagged above 1x).
Throughput: clouds into FAST-LIO (/fastlio/points) vs odometry updates (/fastlio/odometry) after the gate, matched by
stamp; odometry delay = odometry receipt - stamp, and odometry receipt - receipt of the same cloud (p50/p99/max).
With --bag: /<r>/state_estimation (what the planner reads) receipt - stamp from the recorder (an upper bound).
"""
import argparse, json, subprocess
import numpy as np

P99 = {"robot1": 0.196, "robot2": 0.101, "robot3": 0.151}
REF = {"robot1": 3, "robot2": 5, "robot3": 8}
ap = argparse.ArgumentParser()
ap.add_argument("streams"); ap.add_argument("raw"); ap.add_argument("--gate", default=""); ap.add_argument("--bag")
a = ap.parse_args()
lit = subprocess.run(["python3", __file__.replace("stream_eval.py", "stream_report.py"), a.streams],
                     capture_output=True, text=True).stdout.strip().splitlines()
print("(i) literal rule:", lit[-1] if lit else "no data")
Z = np.load(a.raw)
key = lambda t: t.strip("/").replace("/", "__")
gate = {k: float(v) for k, v in (x.split("=") for x in a.gate.split(",") if x)}
bad, flag = [], []
print("(ii) proposal, after the still-gate:")
for r in ("robot1", "robot2", "robot3"):
    pts = Z[key("/%s/fastlio/points" % r)]
    if not len(pts):
        print("  %s: no gated clouds" % r); bad.append(r + " no data"); continue
    g = gate.get(r, pts[:, 0].min())          # fastlio/points only flows after the gate
    out = {}
    for t in ("velodyne_points", "fastlio/points"):
        v = Z[key("/%s/%s" % (r, t))]; v = v[v[:, 0] >= g]
        st = np.sort(v[:, 0]); d = np.diff(st); med = np.median(d); late = v[:, 1] - v[:, 0]
        out[t] = dict(n=len(v), lost=int((d > 1.5 * med).sum()), late_pct=100 * float((late > P99[r]).mean()),
                      p50=np.median(late), p99=np.percentile(late, 99), mx=late.max())
    imu = Z[key("/%s/imu/data" % r)]; imu = imu[imu[:, 0] >= g]
    di = np.diff(np.sort(imu[:, 0])); span = imu[:, 0].max() - imu[:, 0].min()
    ng = int((di > 0.0075).sum()); rate = 100 * ng / max(span, 1e-6); mg = di.max()
    c = out["velodyne_points"]
    print("  %s from sim %.1f: clouds %d lost %d late>%.3f s %.2f%% (p50 %.3f p99 %.3f max %.3f) | IMU gaps %d "
          "(%.1f /100 s, ref %d) max %.3f s" % (r, g, c["n"], c["lost"], P99[r], c["late_pct"], c["p50"], c["p99"],
                                                c["mx"], ng, rate, REF[r], mg))
    if c["lost"] or out["fastlio/points"]["lost"]:
        bad.append("%s lost scans" % r)
    if c["late_pct"] > 2 or out["fastlio/points"]["late_pct"] > 2:
        bad.append("%s late %.2f%%" % (r, max(c["late_pct"], out["fastlio/points"]["late_pct"])))
    if mg > 0.0125:
        bad.append("%s IMU gap %.3f s" % (r, mg))
    if rate > 2 * REF[r]:
        bad.append("%s IMU gap rate %.1f" % (r, rate))
    elif rate > REF[r]:
        flag.append("%s IMU gap rate %.1f (ref %d)" % (r, rate, REF[r]))
    # throughput and delay
    od = Z[key("/%s/fastlio/odometry" % r)]
    od = od[od[:, 0] >= g]
    pin = Z[key("/%s/fastlio/points" % r)]; pin = pin[pin[:, 0] >= g]
    # odometry stamps that the checker saw before its last snapshot: compare up to the last odometry stamp
    last = od[:, 0].max() if len(od) else g
    pin_c = pin[pin[:, 0] <= last]
    rc = dict(zip(np.round(pin_c[:, 0], 4), pin_c[:, 1]))
    m = np.array([(o[1] - rc[s]) for o, s in zip(od, np.round(od[:, 0], 4)) if s in rc])
    dl = od[:, 1] - od[:, 0]
    print("     FAST-LIO: clouds in %d, odometry out %d (matched %d) | delay stamp->odom p50 %.3f p99 %.3f max %.3f s;"
          " cloud receipt->odom p50 %.3f p99 %.3f max %.3f s" % (
              len(pin_c), len(od), len(m), np.median(dl), np.percentile(dl, 99), dl.max(),
              np.median(m) if len(m) else np.nan, np.percentile(m, 99) if len(m) else np.nan, m.max() if len(m) else np.nan))
if a.bag:
    import rosbag
    with rosbag.Bag(a.bag) as b:
        for r in ("robot1", "robot2", "robot3"):
            l = np.array([t.to_sec() - m.header.stamp.to_sec() for _, m, t in
                          b.read_messages(topics=["/%s/state_estimation" % r]) if m.header.stamp.to_sec() >= gate.get(r, 0)])
            if len(l):
                print("     %s /state_estimation at the recorder: receipt - stamp p50 %.3f p99 %.3f max %.3f s (n %d)" % (
                    r, np.median(l), np.percentile(l, 99), l.max(), len(l)))
print("(ii) VERDICT", ("INVALID: " + "; ".join(bad)) if bad else ("valid, FLAGGED: " + "; ".join(flag)) if flag else "valid")
