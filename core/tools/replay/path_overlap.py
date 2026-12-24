#!/usr/bin/env python3
"""How much a robot's driven path overlaps the paths of other robots, for choosing the 4th robot of compose_run.py.

    path_overlap.py --base RUN_DIR [--robots robot1,robot2,robot3] --donor RUN_DIR [--donor RUN_DIR ...] [--until S]

Every robot of every donor run is a candidate. Ground-truth xy paths (gt_lio_diag.jsonl "gt"), resampled every 0.5 m
of path. CSV on stdout, one line per candidate and base robot: the share of the candidate's path that lies within 5
and 10 m of the base robot's path (at any time), the same within 5 m from 60 s on (all runs of one scene start at the
same poses), the share of the common time the two are within 10 m of each other, the median distance to the path and
the candidate's length. "any": the nearest of the base robots. --until: paths up to this simulated time (default:
the shorter of the two runs). Evaluation only."""
import argparse
import json
import os

import numpy as np
from scipy.spatial import cKDTree


def paths(run):
    out = {}
    for line in open(os.path.join(run, "gt_lio_diag.jsonl"), errors="replace"):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        for robot, g in r.get("gt", {}).items():
            out.setdefault(robot, []).append((r["t"], g[0], g[1]))
    return {r: np.array(v) for r, v in out.items()}


def resample(P, step=0.5):
    """(t, x, y) every `step` m of driven path; a standing robot adds nothing."""
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P[:, 1:], axis=0), axis=1))]
    keep = np.r_[True, np.diff(d) > 1e-6]
    d, P = d[keep], P[keep]
    s = np.arange(0.0, d[-1], step)
    return np.stack([np.interp(s, d, P[:, k]) for k in range(3)], axis=1), float(d[-1])


def compare(A, B, t_end):
    """candidate A against base path B (both (t, x, y)) up to t_end"""
    A, B = A[A[:, 0] <= t_end], B[B[:, 0] <= t_end]
    a, length = resample(A)
    b, _ = resample(B)
    d = cKDTree(b[:, 1:]).query(a[:, 1:])[0]
    late = a[:, 0] >= 60
    t = np.arange(10.0, t_end, 1.0)
    sync = np.hypot(*(np.interp(t, A[:, 0], A[:, k]) - np.interp(t, B[:, 0], B[:, k]) for k in (1, 2)))
    return d, late, sync, length


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", required=True)
    ap.add_argument("--robots", default="robot1,robot2,robot3")
    ap.add_argument("--donor", action="append", required=True)
    ap.add_argument("--until", type=float)
    a = ap.parse_args()
    base, name = paths(a.base), lambda run: os.path.basename(run.rstrip("/"))
    robots = [r for r in a.robots.split(",") if r in base]
    print("base,donor,candidate,against,until_s,length_m,within5,within10,within5_after60s,time_within10m,median_m")
    for donor in a.donor:
        for cand, A in sorted(paths(donor).items()):
            t_end = min(A[-1, 0], *(base[r][-1, 0] for r in robots))
            if a.until:
                t_end = min(t_end, a.until)
            rows = []
            for r in robots:
                rows.append((r,) + compare(A, base[r], t_end))
            rows.append(("any", np.min([x[1] for x in rows], axis=0), rows[0][2], np.min([x[3] for x in rows], axis=0),
                         rows[0][4]))
            for r, d, late, sync, length in rows:
                share = lambda v: "%.3f" % float(np.mean(v)) if len(v) else ""
                print(",".join([name(a.base), name(donor), cand, r, "%.0f" % t_end, "%.0f" % length, share(d <= 5),
                                share(d <= 10), share(d[late] <= 5), share(sync <= 10), "%.1f" % np.median(d)]))


if __name__ == "__main__":
    main()
