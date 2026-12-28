#!/usr/bin/env python3
"""Route file for nodes/drive_route.py from a recorded run.

  python3 make_route.py GT.txt OUT.json [--end S] [--rocks ROCKS.npz --clear 1.9]

GT.txt: ground truth of the robot (TUM: t x y z qx qy qz qw; tools/gt_record.py). A point every 0.25 m, from the first movement on.
--rocks: npz with cent (n, 2), hull_xy, hull_n, zmax, ground_z of the scene's rocks: points nearer than --clear m to the outline of a rock
of 0.25 m or more are moved away from it (the recorded robot may have passed too close), then the route is smoothed over 1 m."""
import argparse
import json

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('gt')
ap.add_argument('out')
ap.add_argument('--end', type=float, default=1e9)
ap.add_argument('--rocks')
ap.add_argument('--clear', type=float, default=1.9)
a = ap.parse_args()
g = np.loadtxt(a.gt, ndmin=2)
g = g[np.unique(g[:, 0], return_index=True)[1]]
xy = g[:, 1:3] - g[0, 1:3]
first = max(int(np.argmax(np.hypot(*xy.T) > 0.1)) - 1, 0)
s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
grid = np.arange(s[first], s[-1], 0.25)
k = np.minimum(np.searchsorted(s, grid, side='right'), len(s) - 1)      # where the robot stood, the next point has the time it went on
t, p = g[k, 0] - g[first, 0], np.c_[np.interp(grid, s, xy[:, 0]), np.interp(grid, s, xy[:, 1])]
p, t = p[t <= a.end], t[t <= a.end]
moved = 0.0
if a.rocks:
    z = np.load(a.rocks)
    off = np.r_[0, np.cumsum(z['hull_n'])]
    o = p.copy()
    big = np.where(z['zmax'] - z['ground_z'] >= 0.25)[0]
    for i, m in zip(big, z['cent'][big] - g[0, 1:3]):
        if np.hypot(*(p - m).T).min() > 12:
            continue
        h = z['hull_xy'][off[i]:off[i + 1]] - g[0, 1:3]
        h = (h[:, None] + (np.roll(h, -1, 0) - h)[:, None] * np.linspace(0, 1, 20)[None, :, None]).reshape(-1, 2)
        for _ in range(5):
            d = np.hypot(*(p[:, None] - h[None]).transpose(2, 0, 1)).min(1)
            near = d < a.clear
            u = p[near] - m
            p[near] += u / np.maximum(np.hypot(*u.T), 1e-6)[:, None] * (a.clear - d[near])[:, None]
    q = np.pad(p, ((2, 2), (0, 0)), mode='edge')
    p = sum(q[i:len(q) - 4 + i] for i in range(5)) / 5
    p[0] = o[0]
    moved = float(np.hypot(*(p - o).T).max())
way = float(np.hypot(*np.diff(p, axis=0).T).sum())
with open(a.out, 'w') as f:
    json.dump(dict(source='/'.join(a.gt.split('/')[-2:]), start=[round(float(v), 3) for v in g[0, 1:3]], way=round(way, 1), moved=round(moved, 2),
                   points=[[round(float(u), 2), round(float(x), 3), round(float(y), 3)] for u, (x, y) in zip(t, p)]), f)
print('%s: %.0f m in %.0f s, moved by at most %.2f m' % (a.out, way, t[-1], moved))
