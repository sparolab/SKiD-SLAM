#!/usr/bin/env python3
"""Latest stream_check.py line as a validity verdict. usage: stream_report.py STREAMS.jsonl [--imu-max-gap 0.012]
INVALID if any LiDAR topic lost a scan or has a scan later than one period, or an IMU gap exceeds --imu-max-gap."""
import json, sys
p = sys.argv[1]; gmax = float(sys.argv[sys.argv.index("--imu-max-gap") + 1]) if "--imu-max-gap" in sys.argv else 0.012
d = json.loads(open(p).read().strip().splitlines()[-1])
bad = []
print("sim %.1f s" % d["sim"])
for t, v in d["topics"].items():
    if "period" not in v:
        print("%-28s n %d" % (t, v["n"])); continue
    imu = t.endswith("imu/data")
    print("%-28s n %6d period %.4f max_gap %.3f gaps %d late_max %.3f late>period %d" % (
        t, v["n"], v["period"], v["max_gap"], v["lost"], v["late_max"], v["late_n"]))
    if imu and v["max_gap"] > gmax + 1e-6:
        bad.append("%s gap %.3f s" % (t, v["max_gap"]))
    if not imu and not t.endswith("odometry") and (v["lost"] or v["late_n"]):
        bad.append("%s lost %d late %d" % (t, v["lost"], v["late_n"]))
print("VERDICT", "INVALID: " + "; ".join(bad) if bad else "clean")
