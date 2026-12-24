#!/usr/bin/env python3
"""Compare odometry replays (lio_replay.py outputs) scan by scan. No alignment: both start at the same standstill scan.

  compare_odom.py <input dir> <run a> <run b> [<run a> <run c> ...]      pairs
Prints per pair the position (m) and rotation (deg) differences of /<robot>/lio_core/odometry and fastlio/odometry, and
per run the error against the simulator's pose (first poses aligned).
"""
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

MS = 1000000


def load(run, name):
    t, x = np.load(os.path.join(run, name + '_t.npy')), np.load(os.path.join(run, name + '.npy'))
    return t, x[:, 1:4], x[:, 4:8]


def difference(a, b):
    ta, pa, qa = a
    tb, pb, qb = b
    j = np.clip(np.searchsorted(tb, ta - MS), 0, len(tb) - 1)
    ok = np.abs(tb[j] - ta) <= MS
    dp = np.linalg.norm(pa[ok] - pb[j[ok]], axis=1)
    dr = np.degrees((Rotation.from_quat(qa[ok]).inv() * Rotation.from_quat(qb[j[ok]])).magnitude())
    return {'poses': [len(ta), len(tb)], 'matched': int(ok.sum()),
            'pos_m': {'rms': float(np.sqrt(np.mean(dp ** 2))), 'max': float(dp.max()), 'final': float(dp[-1])},
            'rot_deg': {'rms': float(np.sqrt(np.mean(dr ** 2))), 'max': float(dr.max()), 'final': float(dr[-1])}}


def error(run, gt):
    t, p, q = load(run, 'final')
    t = t * 1e-9
    ok = (t >= gt[0, 0]) & (t <= gt[-1, 0])
    t, p, R = t[ok], p[ok], Rotation.from_quat(q[ok])
    keep = np.concatenate([[True], np.diff(gt[:, 0]) > 0])
    gt = gt[keep]
    gp = np.column_stack([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)])
    gR = Slerp(gt[:, 0], Rotation.from_quat(gt[:, 4:8]))(t)
    gp, gR = gR[0].inv().apply(gp - gp[0]), gR[0].inv() * gR
    p, R = R[0].inv().apply(p - p[0]), R[0].inv() * R
    e = np.linalg.norm(p - gp, axis=1)
    r = np.degrees((gR.inv() * R).magnitude())
    return {'path_m': float(np.linalg.norm(np.diff(gp[::10], axis=0), axis=1).sum()), 'rmse_m': float(np.sqrt(np.mean(e ** 2))),
            'max_m': float(e.max()), 'final_m': float(e[-1]), 'rot_rms_deg': float(np.sqrt(np.mean(r ** 2)))}


def main():
    gt = np.load(os.path.join(sys.argv[1], 'gt.npy'))
    runs = sys.argv[2:]
    for a, b in zip(runs[::2], runs[1::2]):
        for name in ('core', 'final'):
            print('%s | %s  %s: %s' % (os.path.basename(a), os.path.basename(b), name,
                                       json.dumps(difference(load(a, name), load(b, name)))))
    for r in sorted(set(runs)):
        print('%s  error: %s' % (os.path.basename(r), json.dumps(error(r, gt))))


if __name__ == '__main__':
    main()
