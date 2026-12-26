#!/usr/bin/env python3
"""A robot's rock map (rock_map.py's JSON) against the level's true rocks (rocks_truth.py):
  rocks_score.py ROCKS.json TRUTH.npz TRACK.csv X Y      TRACK: t, x, y, ... in /odom's frame; X Y: the robot's start there
An entry belongs to the nearest true rock of 0.15 m or more within 0.5 m of its outline; more entries on one rock are doubles, entries
without a rock are false. Found: true rocks of a height within the lidar's 2.5-12 m of the track (hidden ones are not taken out)."""
import json
import sys

import numpy as np


def outline_distance(p, h):
    a, v = h, np.roll(h, -1, 0) - h
    d = p - a
    cross = v[:, 0] * d[:, 1] - v[:, 1] * d[:, 0]
    if (cross >= 0).all() or (cross <= 0).all():
        return 0.0
    u = np.clip((d * v).sum(1) / np.maximum((v ** 2).sum(1), 1e-12), 0, 1)
    return float(np.linalg.norm(d - u[:, None] * v, axis=1).min())


def main(rocks, truth, track, x, y):
    R, Z = json.load(open(rocks))['rocks'], dict(np.load(truth))
    height, ends = Z['zmax'] - Z['ground_z'], np.cumsum(Z['hull_n'])
    outline = lambda i: Z['hull_xy'][ends[i] - Z['hull_n'][i]:ends[i]]
    way = np.loadtxt(track, delimiter=',')[:, 1:3]
    way = way[np.r_[0, np.where(np.diff(np.floor(np.r_[0, np.cumsum(np.hypot(*np.diff(way, axis=0).T))])) > 0)[0] + 1]]     # every m
    tall, used, false, double, off, wide = np.where(height >= 0.15)[0], {}, [], 0, [], []
    for r in R:
        p = np.array([r['x'] + float(x), r['y'] + float(y)])
        near = tall[np.hypot(*(Z['cent'][tall] - p).T) < 5.0]
        d = [(outline_distance(p, outline(i)), np.hypot(*(Z['cent'][i] - p)), i) for i in near]
        best = min(d, default=(9.0, 9.0, -1))
        if best[0] > 0.5:
            false.append('(%.1f, %.1f) %.2f m high, %.1f wide' % (*p, r['height'], r['width']))
        elif best[2] in used:
            double += 1
        else:
            used[best[2]] = r
            off.append(best[1])
            wide.append(r['width'] / np.ptp(outline(best[2]), axis=0).max())
    d = np.stack([np.hypot(*(Z['cent'] - q).T) for q in way])
    seen = ((d < 12.0) & (d > 2.5)).any(0)
    share = lambda lo, hi: '%d of %d' % (sum(i in used for i in np.where(seen & (height >= lo) & (height < hi))[0]), (seen & (height >= lo) & (height < hi)).sum())
    print('ROCKS %d entries: %d true rocks, %d doubles, %d false | position off, median / largest %.2f / %.2f m, width / true width, median %.1f | found '
          '0.25-0.3 m: %s, 0.3-0.5 m: %s, from 0.5 m: %s' % (len(R), len(used), double, len(false), *(np.percentile(off, [50, 100]) if off else (9, 9)),
                                                            np.median(wide) if wide else 0, share(0.25, 0.3), share(0.3, 0.5), share(0.5, 99)))
    near = np.where(d > 2.5, d, np.inf).min(0)
    print('  found from 0.3 m on, by the nearest distance on the way: ' + ', '.join(
        '%g-%g m: %d of %d' % (lo, hi, sum(i in used for i in np.where(k)[0]), k.sum()) for lo, hi in ((2.5, 5), (5, 8), (8, 11), (11, 12))
        for k in [(near >= lo) & (near < hi) & (height >= 0.3)]))
    for f in false:
        print('  false:', f)


if __name__ == '__main__':
    main(*sys.argv[1:])
