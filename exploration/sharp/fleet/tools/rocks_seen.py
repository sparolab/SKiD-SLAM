#!/usr/bin/env python3
"""How much of the true rocks' outline has been seen by any robot's lidar (scan_rec.py's files), over time.

  python3 rocks_seen.py SCANS_DIR ROCKS.npz --route ROUTE.json --starts "x,y,z;x,y,z;x,y,z" [--height 0.3] [--seconds S] [--out OUT.json]

ROCKS.npz: cent, hull_xy, hull_n, zmax, ground_z of the scene's rocks; --starts: every robot's first ground-truth position in that frame, robot 1 first
(the scans are relative to it; order of the names: sorted, root first). Rocks: at least --height m high and with their outline within 12 m of the route (make_route.py's
file), so the list does not depend on the run. A piece of outline (every 0.05 m) is seen once a lidar point more than 0.1 m above the
ground (or half the rock's height, if less) from a scan within 12 m of the rock lies within 0.35 m of it and the robot stood in front of that
piece (on the outer side of the outline there). Without the second condition the points on a rock's top, which a lidar sees over its near
side, count for the far side too: one pass of a rover then gave 85 % instead of 62 %. That figure is printed beside
it, and the ones within 0.15 m with and without the second condition, to show whether a result depends on the definition.
--seconds: only scans up to S s after robot 1 began to move (its first scan more than 0.2 m from the start; scans come every 2 s).
Prints the share seen by robot 1 alone and by all, at the end and every 30 s; OUT.json has both over time and per rock."""
import argparse
import glob
import json
import os

import numpy as np
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser()
ap.add_argument('scans')
ap.add_argument('rocks')
ap.add_argument('--route', required=True)
ap.add_argument('--starts', required=True)
ap.add_argument('--height', type=float, default=0.3)
ap.add_argument('--seconds', type=float, default=1e9)
ap.add_argument('--out')
a = ap.parse_args()
Z = dict(np.load(a.rocks))
end = np.cumsum(Z['hull_n'])
starts = [np.array([float(v) for v in s.split(',')]) for s in a.starts.split(';')]
assert all(len(s) == 3 for s in starts), 'starts: x,y,z each'
route = np.array(json.load(open(a.route))['points'])[:, 1:3] + starts[0][:2]
tall = Z['zmax'] - Z['ground_z']
rocks = []
for i in np.where((tall >= a.height) & (np.hypot(*(Z['cent'][:, None] - route[None, ::8]).transpose(2, 0, 1)).min(1) < 17))[0]:
    h = Z['hull_xy'][end[i] - Z['hull_n'][i]:end[i]]
    d = np.roll(h, -1, 0) - h
    n = [max(int(np.hypot(*v) / 0.05), 1) for v in d]
    o = np.concatenate([p + v * np.linspace(0, 1, m, endpoint=False)[:, None] for p, v, m in zip(h, d, n)])
    out = np.concatenate([np.repeat([[v[1], -v[0]]], m, 0) for v, m in zip(d, n)])
    out *= np.sign(((o - h.mean(0)) * out).sum(1))[:, None]           # outward normal of every piece
    if cKDTree(route).query(o)[0].min() < 12.0:
        rocks.append(dict(i=int(i), o=o, n=out, length=float(np.hypot(*d.T).sum()), z=Z['ground_z'][i] + min(0.1, tall[i] / 2), c=Z['cent'][i],
                          r=float(np.hypot(*(h - Z['cent'][i]).T).max())))
files = sorted(glob.glob(a.scans + '/*.npz'), key=lambda f: float(os.path.basename(f)[:-4].rsplit('_', 1)[1]))
names = sorted({os.path.basename(f)[:-4].rsplit('_', 1)[0] for f in files})
assert len(names) <= len(starts), names
seen = [[np.zeros(len(r['o']), bool) for r in rocks] for _ in range(8)]       # robot 1 alone, all; the same within 0.35 m only; within 0.15 m only; within 0.15 m and in front
total, rows = sum(r['length'] for r in rocks), []
first = ((float(d['t']), d['position']) for d in (np.load(f) for f in files if os.path.basename(f).startswith(names[0] + '_')))
move = next((t for t, p in first if np.hypot(*p[:2]) > 0.2), 0.0)
share = lambda s: 100 * sum(v.mean() * r['length'] for v, r in zip(s, rocks)) / total
for f in files:
    d = np.load(f)
    k = names.index(os.path.basename(f)[:-4].rsplit('_', 1)[0])
    t = float(d['t'])
    if t > move + a.seconds:
        break
    p = d['points'].astype(float)
    p += starts[k]
    at = d['position'][:2] + starts[k][:2]
    for j, r in enumerate(rocks):
        if np.hypot(*(r['c'] - at)) - r['r'] > 12.0:
            continue
        q = p[(np.hypot(*(p[:, :2] - r['c']).T) < r['r'] + 0.5)]
        q = q[q[:, 2] > r['z']]
        if len(q):
            d = cKDTree(q[:, :2]).query(r['o'], distance_upper_bound=0.35)[0]
            hit = d < 0.35
            outer = ((at - r['o']) * r['n']).sum(1) > 0
            front = hit & outer
            seen[1][j] |= front
            seen[3][j] |= hit
            seen[5][j] |= d < 0.15
            seen[7][j] |= (d < 0.15) & outer
            if k == 0:
                seen[0][j] |= front
                seen[2][j] |= hit
                seen[4][j] |= d < 0.15
                seen[6][j] |= (d < 0.15) & outer
    rows.append((t - move, *(share(s) for s in seen)))
R = np.array(rows)
print('%d rocks of %.2f m and more within 12 m of the route, outline %.1f m; scans %s' % (
    len(rocks), a.height, total, {n: sum(os.path.basename(f).startswith(n + '_') for f in files) for n in names}))
print('seen %.0f s after robot 1 began to move (at %.1f s): robot 1 alone %.1f %%, all robots %.1f %% of the outline; unseen %.1f and %.1f m' % (
    R[-1, 0], move, *R[-1, 1:3], *(total * (1 - R[-1, 1:3] / 100))))
print('other definitions (robot 1, all): within 0.35 m only %.1f, %.1f %%; within 0.15 m only %.1f, %.1f %%; '
      'within 0.15 m and in front %.1f, %.1f %%' % tuple(R[-1, 3:]))
print('over time (s: robot 1, all): ' + ', '.join('%.0f: %.0f, %.0f' % (t, *R[np.searchsorted(R[:, 0], t, side='right') - 1, 1:3])
                                                  for t in np.arange(30, R[-1, 0] + 1, 30)))
if a.out:
    json.dump(dict(total_m=total, over_time=[[round(v, 2) for v in r] for r in rows],
                   rocks=[dict(rock=r['i'], x=round(float(r['c'][0]), 2), y=round(float(r['c'][1]), 2), height=round(float(tall[r['i']]), 2),
                               length=round(r['length'], 2), alone=round(float(s.mean()), 3), all=round(float(q.mean()), 3))
                          for r, s, q in zip(rocks, *seen[:2])]), open(a.out, 'w'), indent=1)
