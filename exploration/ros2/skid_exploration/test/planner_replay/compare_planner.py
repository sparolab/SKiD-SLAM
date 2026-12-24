#!/usr/bin/env python3
"""Two planner replays compared (outputs of drive_ros1.py / drive_ros2.py).

  compare_planner.py <reference> <run> [--self <reference 1> <reference 2>]
--self: two runs of the reference planner with the same seed; their difference S sets the limits, max(2 S, floor), with the
floors written down before the measurement: map 0.1 % of the observed voxels, 0.001 m at the 99.9th percentile of the common
ones, no different status, 5 % different paths (pose count, or any pose more than 0.01 m away), 0.1 % of the announced cells.
"""
import argparse
import json
import os

import numpy as np

FLOOR = {'map_only_in_one': 0.001, 'map_distance_p999_m': 0.001, 'status_different': 0, 'paths_different': 0.05,
         'known_only_in_one': 0.001}


def voxels(run):
    """{voxel key: distance} of the observed voxels, as sorted arrays."""
    b, v = np.load(os.path.join(run, 'blocks.npy')), np.load(os.path.join(run, 'voxels.npy'))
    if not len(b):
        raise SystemExit('%s has an empty map' % run)
    n = len(v) // len(b)
    b = b.astype(np.int64) + (1 << 15)
    key = ((((b[:, 0] << 16) | b[:, 1]) << 16 | b[:, 2])[:, None] * n + np.arange(n)).ravel()
    seen = v[:, 1] > 0
    order = np.argsort(key[seen])
    return key[seen][order], v[seen, 0][order]


def plans(run):
    with open(os.path.join(run, 'plans.json')) as f:
        return json.load(f)


def difference(a, b):
    (ka, da), (kb, db) = voxels(a), voxels(b)
    _, ia, ib = np.intersect1d(ka, kb, assume_unique=True, return_indices=True)
    d = np.abs(da[ia] - db[ib])
    union = len(ka) + len(kb) - len(ia)
    pa, pb = plans(a), plans(b)
    if [p['scan'] for p in pa] != [p['scan'] for p in pb]:
        raise SystemExit('the planner was not called at the same scans')
    apart = []
    for x, y in zip(pa, pb):
        u, v = np.array(x['path']).reshape(-1, 7), np.array(y['path']).reshape(-1, 7)
        apart.append(np.inf if len(u) != len(v) else
                     float(np.linalg.norm(u[:, :3] - v[:, :3], axis=1).max()) if len(u) else 0.0)
    apart = np.array(apart)
    ca, cb = ({tuple(r) for r in np.round(np.load(os.path.join(x, 'known.npy')), 3).tolist()} for x in (a, b))
    finite = apart[np.isfinite(apart)]
    return {'map_only_in_one': (union - len(ia)) / union, 'map_distance_p999_m': float(np.percentile(d, 99.9)),
            'status_different': sum(x['status'] != y['status'] for x, y in zip(pa, pb)),
            'paths_different': float((apart > 0.01).mean()), 'known_only_in_one': len(ca ^ cb) / max(1, len(ca | cb))}, {
            'observed_voxels': [len(ka), len(kb)], 'map_distance_max_m': float(d.max()), 'calls': len(pa),
            'calls_with_a_path': [sum(len(p['path']) > 1 for p in q) for q in (pa, pb)],
            'first_different_call': int(np.argmax(apart > 0.01)) if (apart > 0.01).any() else None,
            'largest_pose_distance_same_count_m': float(finite.max()) if len(finite) else None,
            'different_pose_count': int(np.isinf(apart).sum()), 'announced_cells': [len(ca), len(cb)]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('reference')
    ap.add_argument('run')
    ap.add_argument('--self', nargs=2, dest='pair')
    a = ap.parse_args()
    d, more = difference(a.reference, a.run)
    s = difference(*a.pair)[0] if a.pair else None
    ok = True
    for k, v in d.items():
        if s is None:
            print('%-22s %.6g' % (k, v))
            continue
        limit = max(2 * s[k], FLOOR[k])
        ok &= v <= limit
        print('%-22s %-10.6g limit %-10.6g (S %.6g) %s' % (k, v, limit, s[k], 'met' if v <= limit else 'MISSED'))
    print(json.dumps(more))
    if s is not None:
        raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
