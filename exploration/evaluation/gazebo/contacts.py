"""Line 10 in the Gazebo scenes: do the robots' bodies touch the scene? Everything in the scene's own mesh counts: walls, rock, buildings, cars, trees.

The truth is logged at 2 Hz and interpolated to 20 Hz; the mesh within 2.2 m of the path is sampled every 3 cm. For each pose the points in the body's
height band are compared with the body's outline.
  contact  a mesh point more than 2 cm inside the outline: the sampling, the interpolation and the box itself are not better than that
  near     from 2 cm inside to 3 cm outside: not decidable, named
ANYmal D: its body decides. A point more than 2 cm inside the box that its legs fill
while it walks, but not inside its body, is named as not decidable, and the answer is then "by hand" instead of yes: that box is the farthest reach
of all legs together, and at any moment most of it is empty. The box used before is printed beside it and decides nothing.
Not measured: what feet, wheels or the LiDAR mast touch, and models that stand beside the mesh in the world file. Ground steeper than the band shows as
a contact below a tilted body, so the place is given: look at it before a verdict."""
import math
import os

import numpy as np
from scipy.spatial import cKDTree

import mesh
from records import Missing, each_robot, row, whole, why_not

STEP_S, STEP_M, AROUND_M, INSIDE_M, OUTSIDE_M = .05, .03, 2.2, .02, .03
# half length, half width (cylinder: radius twice), height band about the model origin; a sixth number: the box's middle ahead of the origin. The
# Scout's origin is 0.23 m above its wheels' ground; the ANYmal C: the trunk; the drone: its rotor guard.
# ANYmal D, body: the collision shapes of the link "base" in the model's anymal_d.urdf ($SKID_ASSETS_DIR/anymal_d): a box of 0.894 x 0.1615 x 0.256 m,
# 0.016 m up, and four cylinders of radius 0.089 m whose axes lie 0.08075 m beside the middle.
BODY = {'scout': ('box', .4625, .35, .02, .32), 'anymal_c': ('box', .625, .45, -.15, .30), 'drone': ('cylinder', .40, .40, -.27, .27),
        'anymal_d': ('box', .447, .170, -.112, .144)}
# ANYmal D, walking legs: x -0.576 to 0.543 m, y +-0.336 m (skid_hardware/config/anymal_d/geometry.yaml). Below, 0.19 m above level ground, so that the
# ground itself does not count (the body is 0.594 m up); above, the top of the body.
LEGS = {'anymal_d': ('box', .5595, .336, -.40, .144, -.0165)}
BEFORE = {'anymal_d': BODY['anymal_c']}

BESIDE = {'mine': ['the wall blocks w1 to w6 stand beside the mesh in the world file: contact with them is not looked at']}


def rotations(e):
    r, p, y = np.radians(np.asarray(e)).T
    c, s = np.cos, np.sin
    return np.stack([np.stack([c(y) * c(p), c(y) * s(p) * s(r) - s(y) * c(r), c(y) * s(p) * c(r) + s(y) * s(r)], -1),
                     np.stack([s(y) * c(p), s(y) * s(p) * s(r) + c(y) * c(r), s(y) * s(p) * c(r) - c(y) * s(r)], -1),
                     np.stack([-s(p), c(p) * s(r), c(p) * c(r)], -1)], -2)


def sample(T, step=STEP_M):
    """points on the triangles, no further apart than `step` along their edges"""
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    longest = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - a, axis=1), np.linalg.norm(c - b, axis=1)], axis=0)
    n, out = np.maximum(1, np.ceil(longest / step)).astype(int), []
    for k in np.unique(n):
        m = n == k
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1))
        w = i + j <= k
        u, v = (i[w] / k)[None, :, None], (j[w] / k)[None, :, None]
        A, B, C = a[m][:, None], b[m][:, None], c[m][:, None]
        out.append((A + (B - A) * u + (C - A) * v).reshape(-1, 3))
    return np.concatenate(out).astype(np.float32)


def gaps(t, p, T, body):
    """times at 20 Hz, the smallest signed gap at each (m; 9: nothing within reach), the mesh point it belongs to"""
    kind, L, W, z0, z1, ahead = tuple(body) + (0.,) * (6 - len(body))
    keep = np.r_[True, np.diff(t) > 0]
    t, p = t[keep], p[keep]
    times = np.arange(t[0], t[-1], STEP_S)
    X = np.stack([np.interp(times, t, p[:, k]) for k in (0, 1, 2)], 1)
    E = np.stack([np.interp(times, t, np.degrees(np.unwrap(np.radians(p[:, k])))) for k in (3, 4, 5)], 1)
    gap, at = np.full(len(times), 9.), np.zeros((len(times), 3))
    path = X[np.unique(np.round(X), axis=0, return_index=True)[1]]
    lo, hi, close = T.min(1), T.max(1), np.zeros(len(T), bool)
    for c in path:
        close |= ((lo < c + AROUND_M) & (hi > c - AROUND_M)).all(1)
    if not close.any():
        return times, gap, at
    P = sample(T[close])
    P = P[np.isfinite(cKDTree(path).query(P, distance_upper_bound=AROUND_M)[0])]
    if not len(P):
        return times, gap, at
    tree, M = cKDTree(P), rotations(E)
    for s in range(0, len(times), 400):
        for i, I in zip(range(s, min(s + 400, len(times))), tree.query_ball_point(X[s:s + 400], math.hypot(L + abs(ahead), W) + .35)):
            if not I:
                continue
            q = (P[I] - X[i]) @ M[i]
            band = (q[:, 2] > z0) & (q[:, 2] < z1)
            if not band.any():
                continue
            q = q[band]
            if kind == 'cylinder':
                g = np.hypot(q[:, 0], q[:, 1]) - L
            else:
                x, y = abs(q[:, 0] - ahead) - L, abs(q[:, 1]) - W
                g = np.where((x < 0) & (y < 0), np.maximum(x, y), np.hypot(np.maximum(x, 0), np.maximum(y, 0)))
            j = g.argmin()
            gap[i], at[i] = g[j], P[I][np.flatnonzero(band)[j]]
    return times, gap, at


def events(times, gap, at, chosen):
    """the chosen moments, joined over gaps below 5 s"""
    out = []
    for i in np.flatnonzero(chosen):
        if out and times[i] - times[out[-1][1]] < 5:
            out[-1][1] = i
        else:
            out.append([i, i])
    return ['%.0f-%.0f s (%.2f m at %.1f, %.1f, z %.1f)' % ((times[a], times[b], gap[a:b + 1].min()) + tuple(at[a + gap[a:b + 1].argmin()])) for a, b in out]


def smallest(times, g):
    return '%.2f m at %.0f s' % (g.min(), times[g.argmin()]) if g.min() < 9 else 'never within 0.35 m'


def judge(run, options):
    path = options.get('mesh') or mesh.default_file(run.scene)
    if path is None or run.scene not in mesh.PLACE:
        raise Missing('a mesh of the scene %s: contacts are not judged there' % run.scene)
    if not os.path.exists(path):
        raise Missing('the mesh %s' % path)
    try:
        T = mesh.triangles(path, run.scene)
    except mesh.Unreadable as e:
        raise Missing('the mesh cannot be read (%s)' % e)
    limit = 'no point more than 2 cm inside'

    def one(r):
        body = 'anymal_d' if run.platform[r] == 'anymal_c' and run.env.get('SKID_R%s_ROBOT' % r[5:]) == 'anymal_d' else run.platform[r]
        if body not in BODY:
            return [row(10, 'not shown', '%s: no body outline for %s' % (run.name[r], run.platform[r]), limit)]
        t, p = run.track(r)
        times, g, at = gaps(t, p, T, BODY[body])
        touch, near = events(times, g, at, g < -INSIDE_M), events(times, g, at, (g >= -INSIDE_M) & (g < OUTSIDE_M))
        least = smallest(times, g)
        answer = 'no' if touch else 'yes' if whole(run, options, r) else 'not shown'
        note = touch[:8] + (['near, not decidable: %d, %s' % (len(near), '; '.join(near[:5]))] if near else [])
        value = '%s: %d contacts, smallest gap %s' % (run.name[r], len(touch), least)
        if body in LEGS:
            _, l, where = gaps(t, p, T, LEGS[body])
            legs = events(times, l, where, (l < -INSIDE_M) & (g >= -INSIDE_M))
            value += "; in the box of its legs only, not decidable: %d" % len(legs)
            note += ['in the box of the walking legs, not in the body: ' + ', '.join(legs[:8])] if legs else []
            answer = 'by hand' if legs and answer == 'yes' else answer
            _, b, where = gaps(t, p, T, BEFORE[body])
            old = events(times, b, where, b < -INSIDE_M)
            note += ['with the box of the ANYmal C, for comparison (%.2f x %.2f m, decides nothing): %d contacts, smallest gap %s%s' % (
                2 * BEFORE[body][1], 2 * BEFORE[body][2], len(old), smallest(times, b), ': ' + ', '.join(old[:8]) if old else '')]
        note += BESIDE.get(run.scene, [])
        note += [why_not(run, options, r)] if answer == 'not shown' else []
        return [row(10, answer, value, limit, '; '.join(note))]
    return each_robot(run, 10, one)
