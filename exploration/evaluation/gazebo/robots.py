"""A report beside the 14 lines, which judges nothing: how near the robots came to each other in a Gazebo scene. Line 10 looks at the scene only, and
no record of a run names a contact of two robots.

The truth is logged at 2 Hz and interpolated to 20 Hz. A ground robot is its outline seen from above and its height, the drone a cylinder. Between two
bodies counts the distance from above, or how far the outlines overlap, and how far one is above the other. A gap below zero: the outlines overlap by so
much and neither body is above the other. The ANYmal's outline is that of its data sheet (0.93 x 0.53 m, standing, legs included); what a swinging leg
or a LiDAR mast touches is not looked at, so an overlap of a few centimetres is a near miss or a touch, and nothing here tells which."""
import itertools
import math

import numpy as np

from records import row

NEAR_M, STEP_S = 6., .05
# half length and half width, or radius; lower and upper end about the model origin
BODY = {'scout': ((.4625, .35), -.20, .32), 'anymal_c': ((.465, .265), -.50, .30), 'drone': (.40, -.27, .27)}


def corners(x, y, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + i * half[0] * c - j * half[1] * s, y + i * half[0] * s + j * half[1] * c) for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))])


def to_edges(p, Q):
    """distance of the points p to the closed line through the corners Q"""
    a, d = Q, np.roll(Q, -1, axis=0) - Q
    u = np.clip(((p[:, None] - a) * d).sum(-1) / (d * d).sum(-1), 0, 1)
    return np.hypot(*np.moveaxis(p[:, None] - a - u[..., None] * d, -1, 0)).min()


def apart(A, B):
    """distance of two rectangles, or minus the shortest way that would separate them"""
    push = np.inf
    for R in (A, B):
        for e in (R[0] - R[1], R[1] - R[2]):
            e = e / np.hypot(*e)
            a, b = A @ e, B @ e
            push = min(push, min(a.max(), b.max()) - max(a.min(), b.min()))
    return -push if push > 0 else min(to_edges(A, B), to_edges(B, A))


def from_above(p, a, q, b):
    """the same for two poses (x, y, z, roll, pitch, yaw in degrees) with the outlines a and b"""
    if not isinstance(a, tuple) and not isinstance(b, tuple):
        return math.hypot(p[0] - q[0], p[1] - q[1]) - a - b
    if not isinstance(a, tuple):
        p, a, q, b = q, b, p, a
    A = corners(p[0], p[1], math.radians(p[5]), a)
    if isinstance(b, tuple):
        return apart(A, corners(q[0], q[1], math.radians(q[5]), b))
    c, s = math.cos(math.radians(p[5])), math.sin(math.radians(p[5]))
    d = q[0] - p[0], q[1] - p[1]
    x, y = abs(c * d[0] + s * d[1]) - a[0], abs(c * d[1] - s * d[0]) - a[1]
    return (max(x, y) if x < 0 and y < 0 else math.hypot(max(x, 0), max(y, 0))) - b


def gap(p, one, q, other):
    flat = from_above(p, one[0], q, other[0])
    above = max(p[2] + one[1] - q[2] - other[2], q[2] + other[1] - p[2] - one[2])       # how far the lower end of one is above the upper end of the other
    return max(flat, above) if flat < 0 or above < 0 else math.hypot(flat, above)


def meeting(run, a, b):
    """(smallest gap, its time, seconds with a gap below zero, their first moment), or None when the two never came within 6 m"""
    (t, p), (s, q) = run.track(a), run.track(b)
    times = np.arange(max(t[0], s[0]), min(t[-1], s[-1]), STEP_S)
    at = lambda t, p: np.stack([np.interp(times, t, p[:, k]) for k in (0, 1, 2)] + [np.interp(times, t, np.degrees(np.unwrap(np.radians(p[:, k])))) for k in (3, 4, 5)], 1)
    P, Q = at(t, p), at(s, q)
    near = np.flatnonzero(np.linalg.norm(P[:, :3] - Q[:, :3], axis=1) < NEAR_M)
    if not len(near):
        return None
    g = np.array([gap(P[i], BODY[run.platform[a]], Q[i], BODY[run.platform[b]]) for i in near])
    under = near[g < 0]
    return g.min(), times[near[g.argmin()]], len(under) * STEP_S, times[under[0]] if len(under) else None


def together(run, options):
    rows = []
    for a, b in itertools.combinations(run.robots, 2):
        name = '%s-%s' % (run.name[a], run.name[b])
        if run.platform[a] not in BODY or run.platform[b] not in BODY:
            rows.append(row('robots', '', '', '', '%s: no body outline' % name))
            continue
        m = meeting(run, a, b)
        rows.append(row('robots', '', '%s: never within %g m of each other' % (name, NEAR_M)) if m is None else row('robots', '',
                    '%s: smallest gap %.2f m at %.0f s' % (name, m[0], m[1]) + (', outlines overlap for %.1f s from %.0f s on' % (m[2], m[3]) if m[2] else '')))
    return rows
