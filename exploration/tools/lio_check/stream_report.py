#!/usr/bin/env python3
"""Latest stream_check.py line as a validity verdict (rule fixed 2026-12-18 by Coauthor Manager, before uvXYuS results).
usage: stream_report.py STREAMS.jsonl
INVALID  any IMU stamp gap longer than 12 ms (> 2 missing samples; stamps are 1 ms sim steps, so >= 13 ms);
         any lost LiDAR scan (stamp gap > 1.5 x median period) or late LiDAR scan (sim receipt time - header stamp
         > the median scan period) on /<r>/velodyne_points or /<r>/fastlio/points;
         a per-robot rate of IMU gaps (> 1.5 x median period, i.e. 10-12 ms) above 2x the unloaded reference.
FLAG     that rate between 1x and 2x the reference.
Reference: anchor_run_aFG0YA bag (sspp-explore-dev, no quota), sim 20-120 s: robot1/2/3 = 3 / 5 / 8 per 100 s.
The rate is counted from the first IMU message the checker saw to the line's sim time."""
import json, sys
REF = {"robot1": 3, "robot2": 5, "robot3": 8}
rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
d = rows[-1]
t0 = next((r["sim"] for r in rows if any(v.get("n", 0) > 0 for v in r["topics"].values())), 0.0)
span = max(d["sim"] - t0, 1e-6)
bad, flag = [], []
print("sim %.1f s (checker span %.1f s)" % (d["sim"], span))
for t, v in d["topics"].items():
    if "period" not in v:
        print("%-28s n %d" % (t, v["n"])); continue
    r = t.split("/")[1]
    line = "%-28s n %6d period %.4f max_gap %.3f gaps %d late_max %.3f late>period %d" % (
        t, v["n"], v["period"], v["max_gap"], v["lost"], v["late_max"], v["late_n"])
    if t.endswith("imu/data"):
        rate = 100 * v["lost"] / span
        line += " | gap rate %.1f /100 s (ref %d)" % (rate, REF[r])
        if v["max_gap"] > 0.0125:
            bad.append("%s gap %.3f s > 12 ms" % (t, v["max_gap"]))
        if rate > 2 * REF[r]:
            bad.append("%s gap rate %.1f > 2x ref %d" % (t, rate, REF[r]))
        elif rate > REF[r]:
            flag.append("%s gap rate %.1f in (1x, 2x] of ref %d" % (t, rate, REF[r]))
    elif (t.endswith("velodyne_points") or t.endswith("fastlio/points")) and (v["lost"] or v["late_n"]):
        bad.append("%s lost %d late %d" % (t, v["lost"], v["late_n"]))
    print(line)
print("VERDICT", ("INVALID: " + "; ".join(bad)) if bad else ("valid, FLAGGED: " + "; ".join(flag)) if flag else "valid")
