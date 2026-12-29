# SKiD-SLAM++: registrations between robots judged by what the robots saw through, SKID_CROSS_CONTRADICTION=on (default off: this
# module is not loaded).
"""The dense check (commergepp_guided.dense_check) refuses a registration when the GICP error per inlier, a mean, is above its limit.
A few points make that mean: where one robot sees a surface that the other does not, its points are paired with some other surface up
to correspondence_m away.  Right registrations are refused for that alone, and wrong ones can lie lower than right ones, so no value
of the limit parts them.

With this option another question takes its place: does the registration put a surface where the other robot looked through?  After
GICP every point above the ground of one robot is looked up in the scans of the other, both ways:

  agrees       a beam in the point's direction (cells of cell_deg, the cell and its eight neighbours) ended near it: within
               delta_m + grow x its range
  contradicts  every beam in that direction went farther than that: the other robot saw this place empty
  nothing      the beams ended before it, or there are too few in that direction: hidden, or outside the field of view

Of the scans that say something the majority counts.  The registration is kept when less than max_share of the compared points
contradict, in either direction; with fewer than min_compared of them in one direction there is little to go by, and the limit on
the error per inlier must hold as well.  All other tests stay: convergence, inliers and the two-way closure of the dense check, the
level gate, the pool and join rule, PCM.  Ground is left out because flat ground agrees with every place."""
import time

import numpy as np

inv = np.linalg.inv


class Params:
    max_share = 0.05            # of the compared points may contradict, less than this in both directions
    min_compared = 500          # with fewer compared points in one direction the limit on the error per inlier decides too
    delta_m = 0.5               # a beam ended at the point: within this much of it ...
    grow = 0.01                 # ... and this much more per metre of range
    cell_deg = 1.0
    min_cells = 4               # of the nine cells around a direction, with a beam: fewer say nothing
    reach_m = (1.0, 60.0)       # points nearer or farther than this from the other LiDAR are not compared
    body_m = 0.5                # returns nearer than this are the robot itself
    min_range_m = 3.0           # as the dense check: a scan's own points from here on
    ground_m = 0.3              # above the lowest point of the 3 x 3 m around it: not ground
    voxel_m = 0.4               # one point per cube


def thinned(P, size):
    """One point of ``P`` per cube of ``size``."""
    k = np.floor(P / size).astype(np.int64)
    k -= k.min(0)
    m = k.max(0) + 1
    return P[np.unique((k[:, 0] * m[1] + k[:, 1]) * m[2] + k[:, 2], return_index=True)[1]]


def above_ground(P, height, cell=1.0):
    """The points of ``P`` (map frame, z up) more than ``height`` above the lowest one in their cell and the eight around it."""
    c = np.floor(P[:, :2] / cell).astype(np.int64)
    c -= c.min(0) - 1
    width = c[:, 1].max() + 2
    cells, at = np.unique(c[:, 0] * width + c[:, 1], return_inverse=True)      # the cells that hold points: a stray far point costs one
    low = np.full(len(cells), np.inf)
    np.minimum.at(low, at, P[:, 2])
    around = low.copy()
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            k = np.minimum(np.searchsorted(cells, cells + i * width + j), len(cells) - 1)
            m = cells[k] == cells + i * width + j
            around[m] = np.minimum(around[m], low[k[m]])
    return P[P[:, 2] > around[at] + height]


class Beams:
    """The ranges of one scan (sensor frame) by direction."""
    SPAN = 1e4                  # m, more than any range: cell x SPAN + range sorts by cell, then by range

    def __init__(self, scan, p):
        self.p, self.na, self.ne = p, int(round(360 / p.cell_deg)), int(round(180 / p.cell_deg))
        q = np.asarray(scan, dtype=np.float64).reshape(-1, 3)
        r = np.linalg.norm(q, axis=1)
        ok = np.isfinite(r) & (r > p.body_m) & (r < 0.5 * self.SPAN)
        q, r = q[ok], r[ok]
        a, e = self.cell(q, r)
        self.key = np.sort((a * self.ne + e) * self.SPAN + r)
        cells, first = np.unique((self.key // self.SPAN).astype(np.int64), return_index=True)
        self.nearest = np.full(self.na * self.ne, np.inf)        # range of the nearest return in a cell; inf: no beam
        self.nearest[cells] = self.key[first] - cells * self.SPAN

    def cell(self, q, r):
        d = self.p.cell_deg
        # Copies: numpy has a second arctan2 that differs in the last bit, and takes it when the result comes to lie right behind
        # an array whose columns it is given.  A beam on the border of a cell then changes its cell from one call to the next.
        a = (np.degrees(np.arctan2(q[:, 1].copy(), q[:, 0].copy())) // d).astype(np.int64) % self.na
        e = ((np.degrees(np.arcsin(np.clip(q[:, 2] / r, -1.0, 1.0))) + 90.0) // d).astype(np.int64)
        return a, np.clip(e, 0, self.ne - 1)

    def look(self, q):
        """For points ``q`` (sensor frame): 1 every beam went past, -1 one ended there, 0 nothing known."""
        p = self.p
        out, r = np.zeros(len(q), np.int8), np.linalg.norm(q, axis=1)
        use = np.nonzero((r > p.reach_m[0]) & (r < p.reach_m[1]))[0]
        q, r = q[use], r[use]
        a, e = self.cell(q, r)
        d = p.delta_m + p.grow * r
        cells = np.stack([np.where((e + j >= 0) & (e + j < self.ne), ((a + i) % self.na) * self.ne + e + j, -1)
                          for i in (-1, 0, 1) for j in (-1, 0, 1)])
        ranges = np.where(cells >= 0, self.nearest[cells], np.inf)
        nearest = ranges.min(0)
        known = np.isfinite(ranges).sum(0) >= p.min_cells
        past = known & (r < nearest - d)
        there = known & (np.abs(nearest - r) <= d)
        # the nearest return lies before the point: did a farther one of these cells end at it?
        k = np.nonzero(known & (nearest < r - d))[0]
        for w in cells:
            k = k[~there[k]]
            c = w[k]
            m = c >= 0
            c, i = c[m], k[m]
            base = c * self.SPAN
            there[i] |= (np.searchsorted(self.key, base + (r[i] - d[i]), "left") <
                         np.searchsorted(self.key, base + (r[i] + d[i]), "right"))
        out[use[past]], out[use[there]] = 1, -1
        return out


class Contradiction:
    def __init__(self, params=None):
        self.p = params or Params()

    def side(self, scans):
        """What one robot gives: its points above the ground in its map, and (beams, map -> sensor) of each scan."""
        p, far = self.p, []
        for q, T in scans:
            q = np.asarray(q, dtype=np.float64)
            r = np.linalg.norm(q, axis=1)
            q = q[(r >= p.min_range_m) & (r < 0.5 * Beams.SPAN)]
            far.append(q @ T[:3, :3].T + T[:3, 3])
        P = np.vstack(far) if far else np.zeros((0, 3))
        P = P[np.isfinite(P).all(1)]
        return (above_ground(thinned(P, p.voxel_m), p.ground_m) if len(P) else P), [(Beams(q, p), inv(T)) for q, T in scans]

    def one_way(self, points, H, beams):
        """(contradicting, agreeing) of ``points`` put into the other robot's map by ``H``, by the majority of its scans."""
        q = points @ H[:3, :3].T + H[:3, 3]
        past, there = np.zeros(len(q), int), np.zeros(len(q), int)
        for b, T in beams:
            v = b.look(q @ T[:3, :3].T + T[:3, 3])
            past += v == 1
            there += v == -1
        return int((past > there).sum()), int(((there >= past) & (there > 0)).sum())

    def count(self, A, B, H):
        """``A``, ``B``: [(scan in the sensor frame, its pose in that robot's map)], ``H``: map A <- map B.
        [(contradicting, agreeing) of B's points in A's scans, of A's points in B's scans]"""
        (PA, SA), (PB, SB) = self.side(A), self.side(B)
        return [self.one_way(PB, H, SA), self.one_way(PA, inv(H), SB)]

    def judge(self, q, A, B):
        """Puts the share of contradicting points in the place of the limit on the error per inlier in ``q``, the result of
        dense_check() on the scans ``A`` and ``B``.  A registration refused for another reason is not looked at."""
        if "H" not in q or set(q["failed"]) - {"gicp_fitness"}:
            return
        p, t0 = self.p, time.perf_counter()
        n = self.count(A, B, q["H"])
        share, compared = [c / max(1, c + a) for c, a in n], [c + a for c, a in n]
        if max(share) >= p.max_share:
            q["failed"] = ["contradiction"]
        elif min(compared) >= p.min_compared:
            q["failed"] = []
        q.update(accepted=not q["failed"], contradiction=[round(x, 4) for x in share], compared=compared,
                 contradiction_seconds=round(time.perf_counter() - t0, 3))
