#!/usr/bin/env python3
"""LiDAR receipt lateness after start-up, per robot, for one or more runs (stream_check.py raw .npz + jsonl).

usage: lateness_compare.py LABEL=STREAMS.jsonl,RAW.npz [...] [--from-sim 15]
Per run and robot (clouds on /<r>/velodyne_points, sim receipt - header stamp, from --from-sim on):
  n, p50, p99, max, share > 0.1 s; FAST-LIO odometry updates vs gated clouds (/fastlio/points) up to the last
  odometry stamp; and lateness binned by the RTF of the checker's ~10 s wall windows (sim advance / wall advance).
"""
import json, sys
import numpy as np

args = [x for x in sys.argv[1:] if "=" in x and not x.startswith("--")]
t0 = float(sys.argv[sys.argv.index("--from-sim") + 1]) if "--from-sim" in sys.argv else 15.0
key = lambda t: t.strip("/").replace("/", "__")
for spec in args:
    lab, files = spec.split("=", 1); js, raw = files.split(",")
    rows = [json.loads(l) for l in open(js) if l.strip()]
    Z = np.load(raw)
    win = [(a["sim"], b["sim"], (b["sim"] - a["sim"]) / max(b["wall"] - a["wall"], 1e-6)) for a, b in zip(rows, rows[1:])]
    print("== %s (from sim %.0f s)" % (lab, t0))
    for r in ("robot1", "robot2", "robot3"):
        k = key("/%s/velodyne_points" % r)
        if k not in Z or not len(Z[k]):
            continue
        v = Z[k]; v = v[v[:, 0] >= t0]
        if not len(v):
            continue
        l = v[:, 1] - v[:, 0]
        pin = Z[key("/%s/fastlio/points" % r)]; od = Z[key("/%s/fastlio/odometry" % r)]
        pin = pin[pin[:, 0] >= t0]; od = od[od[:, 0] >= t0]
        last = od[:, 0].max() if len(od) else t0
        nin = int((pin[:, 0] <= last).sum()); nout = len(np.unique(np.round(od[:, 0], 4)))
        print("  %s clouds %d: late p50 %.3f p99 %.3f max %.3f s, >0.1 s %.1f%% | FAST-LIO in %d out %d" % (
            r, len(v), np.median(l), np.percentile(l, 99), l.max(), 100 * (l > 0.1).mean(), nin, nout))
        bins = {}
        for s0, s1, rtf in win:
            m = (v[:, 0] >= s0) & (v[:, 0] < s1)
            if m.sum():
                b = round(rtf, 2) if rtf < 0.1 else round(rtf, 1)
                bins.setdefault(b, []).extend(l[m])
        if r == "robot1":
            for b in sorted(bins):
                x = np.array(bins[b])
                print("     RTF %-5s n %4d p50 %.3f >0.1 s %.0f%%" % (b, len(x), np.median(x), 100 * (x > 0.1).mean()))
