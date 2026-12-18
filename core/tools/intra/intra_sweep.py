#!/usr/bin/env python3
"""Threshold sweep of the intra-robot loop closing on a run's keyframe dumps, scored against the Gazebo GT.

usage: intra_sweep.py <run_dir> <intra_replay binary> <out_dir> [--robots robot1,robot2,robot3] [--jobs 2]
       [--min-score 0.3,0.4,0.5] [--fitness 0.1,0.2,0.3] [--recorded 1] [--true-m 1.0]

Per robot and setting, intra_replay runs over <run_dir>/keyframes/<robot>.kfdump. A candidate is TRUE when its
registered relative translation (query in match) agrees within --true-m with GT's (gt_lio_diag.jsonl, 2 Hz base pose,
nearest sample; the LiDAR lever arm is ignored). For each setting it reports: candidates, true, accepted, FALSE
accepted (must be 0), and the keyframe position error vs GT, raw and corrected (SE3 alignment on the keyframes of
the first 150 s): z error at 300/600/900 s, max |z| and the 3D RMSE.
Out: <out_dir>/sweep.csv and one replay folder per setting.
"""
import argparse
import csv
import itertools
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def load_gt(run):
    gt = {}
    with open(os.path.join(run, "gt_lio_diag.jsonl")) as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            for r, p in d.get("gt", {}).items():
                gt.setdefault(r, []).append((d["t"], p[0], p[1], p[2], p[3], p[4], p[5]))
    return {r: np.array(v) for r, v in gt.items()}


def gt_at(g, stamps):
    i = np.clip(np.searchsorted(g[:, 0], stamps), 1, len(g) - 1)
    j = np.where(np.abs(g[i - 1, 0] - stamps) < np.abs(g[i, 0] - stamps), i - 1, i)
    return g[j, 1:4], np.abs(g[j, 0] - stamps)


def gt_pose(g, t):
    """4x4 GT base pose at the sample nearest t (x y z roll pitch yaw[deg], R = Rz Ry Rx)."""
    r = g[np.argmin(np.abs(g[:, 0] - t))]
    a, b, c = np.radians(r[4:7])
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = r[1:4]
    return T


def align(src, dst):
    """R, t with dst ~ R src + t (Kabsch, no scale)."""
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((src - ms).T @ (dst - md))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, md - R @ ms


def evaluate(out, g, true_m, align_s=150.0):
    P = np.genfromtxt(os.path.join(out, "poses.csv"), delimiter=",", names=True)
    st = np.atleast_1d(P["stamp"])
    raw = np.stack([P["x"], P["y"], P["z"]], 1)
    cor = np.stack([P["cx"], P["cy"], P["cz"]], 1)
    G, dt = gt_at(g, st)
    ok = dt < 0.6
    n0 = max(30, int(np.searchsorted(st, st[0] + align_s)))  # keyframes of the first align_s seconds
    R, t = align(raw[:n0], G[:n0])
    res = {"keyframes": int(len(st))}
    for name, X in (("raw", raw), ("cor", cor)):
        E = (X @ R.T + t) - G
        E = E[ok]
        s = st[ok]
        res[name + "_rmse"] = float(np.sqrt((E ** 2).sum(1).mean()))
        res[name + "_zmax"] = float(np.abs(E[:, 2]).max())
        for T in (300, 600, 900):
            k = np.searchsorted(s, T)
            res[f"{name}_z{T}"] = float(E[min(k, len(s) - 1), 2]) if k < len(s) else float("nan")
    C = []
    with open(os.path.join(out, "candidates.csv")) as f:
        C = list(csv.DictReader(f))
    n_true = n_acc = n_false = n_true_acc = 0
    worst = 0.0
    if C:
        qs = np.array([float(c["query_stamp"]) for c in C])
        ms = np.array([float(c["match_stamp"]) for c in C])
        Gq, _ = gt_at(g, qs)
        Gm, _ = gt_at(g, ms)
        dist = np.linalg.norm(Gq - Gm, axis=1)
        for c, d in zip(C, dist):
            # TRUE: the registered relative translation (query in match) agrees with GT's within true_m
            Trel = np.linalg.inv(gt_pose(g, float(c["match_stamp"]))) @ gt_pose(g, float(c["query_stamp"]))
            reg = np.array([float(c["dx"]), float(c["dy"]), float(c["dz"])])
            err = float(np.linalg.norm(reg - Trel[:3, 3])) if float(c["fitness"]) >= 0 else float(d)
            tr = bool(err < true_m)
            acc = c["accepted"] == "1"
            n_true += int(tr)
            n_acc += int(acc)
            n_true_acc += int(tr and acc)
            if acc and not tr:
                n_false += 1
                worst = max(worst, err)
    res.update(candidates=len(C), true=n_true, accepted=n_acc, true_accepted=n_true_acc, false_accepted=n_false,
               worst_false_m=worst)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("binary")
    ap.add_argument("out")
    ap.add_argument("--robots", default="robot1,robot2,robot3")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--min-score", default="0.3,0.4,0.5")
    ap.add_argument("--fitness", default="0.1,0.2,0.3")
    ap.add_argument("--recorded", default="1")
    ap.add_argument("--true-m", type=float, default=1.0)
    ap.add_argument("--extra", default="", help="more key=value for intra_replay, comma separated")
    a = ap.parse_args()
    gt = load_gt(a.run)
    jobs = []
    for r, s, fit, rec in itertools.product(a.robots.split(","), a.min_score.split(","), a.fitness.split(","),
                                             a.recorded.split(",")):
        out = os.path.join(a.out, f"{r}_s{s}_f{fit}_rec{rec}")
        args = [a.binary, os.path.join(a.run, "keyframes", r + ".kfdump"), out, f"min_score={s}",
                f"icp_max_fitness={fit}", f"recorded={rec}"] + [x for x in a.extra.split(",") if x]
        jobs.append((r, s, fit, rec, out, args))

    def run(j):
        r, s, fit, rec, out, args = j
        p = subprocess.run(args, capture_output=True, text=True)
        if p.returncode != 0:
            return j, {"error": p.stderr.strip()[-300:]}
        res = evaluate(out, gt[r], a.true_m)
        res["log"] = p.stdout.strip()
        return j, res

    rows = []
    with ThreadPoolExecutor(a.jobs) as ex:
        for j, res in ex.map(run, jobs):
            r, s, fit, rec, out, _ = j
            row = dict(robot=r, min_score=s, icp_max_fitness=fit, recorded=rec, **res)
            rows.append(row)
            print(json.dumps(row), flush=True)
    keys = sorted({k for r in rows for k in r}, key=lambda k: (k not in ("robot", "min_score", "icp_max_fitness",
                                                                          "recorded"), k))
    with open(os.path.join(a.out, "sweep.csv"), "w") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    sys.exit(main())
