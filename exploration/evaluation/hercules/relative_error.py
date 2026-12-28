"""Beside line 9, a report without a limit: how wrong each robot has the place of each teammate, seen from itself.

Why it stands beside line 9: that line compares a teammate's place with the teammate's own odometry tied to the truth at the start,
so it shows mostly how far two odometries have drifted apart, and can call a right place wrong or hide a tilted map.

At every stamp that both robots' poses (state_*.csv, 10 Hz) and the truth have in common:
  estimate   the teammate's own pose through the newest frame the robot has published, minus the robot's own pose
  truth      the same from truth.bin, both at the LiDAR
Both vectors are compared in the robot's body at that moment, so no tie between map and world is needed."""
import itertools

import numpy as np

from records import Missing, pose6_rad, row
from truth import Truth, matrices


def _poses(run, truth, r):
    """stamps, true rotation, true LiDAR place, own rotation, own place, at the stamps both have"""
    lines = [l.split(',') for l in run.text('state_%s.csv' % r).split('\n')[1:] if l.count(',') == 7]
    if not lines:
        raise Missing('state_%s.csv' % r)
    stamp, own = np.array([int(l[0]) for l in lines], 'i8'), np.array([[float(x) for x in l[1:]] for l in lines])
    i = np.minimum(np.searchsorted(truth.ns, stamp), len(truth.ns) - 1)
    same = truth.ns[i] == stamp
    true = truth.pose(r)[i[same]]
    R = matrices(true[:, 3:7])
    return stamp[same], R, true[:, :3] + R @ run.mount[r], matrices(own[same, 3:]), own[same, :3]


def errors(run, poses, r, q):
    """(times, error m, height part m, true distance m) or None"""
    frames = [(e['replay_time'], pose6_rad(e['frames'][q])) for e in run.jl('skid_merge/fusion_%s.jsonl' % r, must=True) if e.get('event') == 'frames' and q in e['frames']]
    if not frames:
        return None
    (sa, Ra, pa, Oa, oa), (sb, _, pb, _, ob) = poses[r], poses[q]
    s, i, j = np.intersect1d(sa, sb, return_indices=True)
    n = np.searchsorted([t for t, _ in frames], s * 1e-9 + 1e-6, side='right') - 1
    i, j, s, n = i[n >= 0], j[n >= 0], s[n >= 0], n[n >= 0]
    if not len(s):
        return None
    T = np.array([f for _, f in frames])[n]
    seen = np.einsum('nij,nj->ni', T[:, :3, :3], ob[j]) + T[:, :3, 3] - oa[i]       # in the robot's map
    true = pb[j] - pa[i]                                                           # in the world
    e = np.einsum('nij,nkj,nk->ni', Ra[i], Oa[i], seen) - true
    return s * 1e-9, np.linalg.norm(e, axis=1), abs(e[:, 2]), np.linalg.norm(true, axis=1)


def relative_error(run, options):
    truth, rows = Truth(run), []
    poses = {r: _poses(run, truth, r) for r in run.robots}
    for r, q in itertools.permutations(run.robots, 2):
        x, note = errors(run, poses, r, q), '%s seen from %s; a report without a limit%s' % (run.name[q], run.name[r], '; ' + truth.gap if truth.gap else '')
        if x is None:
            rows.append(row('9, beside', '', 'no frame was published', '', note))
            continue
        t, e, height, far = x
        m = e.argmax()
        rows.append(row('9, beside', '', 'median %.2f, 90 %% %.2f, largest %.2f m at %.1f s (height part %.2f, %.0f m apart), at the end %.2f' % (np.median(e), np.percentile(e, 90), e[m], t[m], height[m], far[m], e[-1]), '', note))
    return rows
