# From sparolab/Hexplore fed155c (hogyun2; Commerge++ merge server 3b828b0), ros1/server/merge/hexplore_commerge/scripts/commergepp_rssi.py.
# In SKiD-SLAM++ one instance runs per robot (core/tools/replay), fed only with what that robot holds or received.
"""RSSI consistency of merge candidates (HEX_COMMERGEPP_RSSI=on): no ROS, numpy only; used by commergepp_worker.py.

Every robot receives the fixed anchor.  With the radio set-up's own model (free space: level = P0 - 10 n log10 d,
P0 the level at 1 m from the transmit power and the frequency, n = 2) a level is a distance d from the robot's
antenna to the anchor's.  Two antennas s apart have distances to the anchor that differ by at most s (triangle
inequality, 3D), in whatever frames the two robots map.  A place that only looks like another one cannot fake that.

  cell         keyframes i of robot A and j of robot B may enter the affinity only if
                   |d_i - d_j| <= reach + margin
               reach: how far apart the two keyframes of one affinity cell can be (10 m: the affinity gives no
               cell between keyframes further apart, and right hypotheses' keyframes were up to 6.7 m apart);
               margin: the antenna is not the sensor (lever arms) and the level is taken up to max_age_s from the
               keyframe's time.
  hypothesis   a hypothesis says how far apart its two keyframes' sensors are (s = |t| of its relative
               transform), so it must satisfy   |d_a - d_b| <= s + margin + e
               e: how wrong s may be in a hypothesis that still counts as right (2 m, as everywhere in this
               package: FAR_M of the join's member check).  No reach in it.

A level known to +-sigma dB is the distance interval [d 10^(-sigma/(10 n)), d 10^(sigma/(10 n))]; |d_i - d_j| above
is the gap between the two intervals (0 when they overlap), so the rule only removes what the levels exclude.
No statement, and the candidate passes: a keyframe without a level around its time, a level below the receiver's
floor, robots without a common anchor.  With several anchors every common one must agree.

Valid where the level is a function of the distance (the distance-only radio model of the scenes).  Behind a wall a
ray-traced or real level drops within a few metres; the caller gives only levels of a distance-only model.
"""
import bisect

import numpy as np


class Params:
    sigma_db = 1.0        # how well a level is known: the uncertainty floor the RSSI gradient assumes (HEX_GRAD_NOISE_DB)
    reach_m = 10.0        # two keyframes of one affinity cell are at most this far apart
    margin_m = 1.0        # lever arms antenna - sensor of both robots (2 x 0.31 m) + motion within max_age_s
    hypothesis_error_m = 2.0   # a hypothesis up to this far off is still a right one: its separation may be that wrong
    floor_dbm = -90.0     # below it a level says nothing
    exponent = 2.0        # free space
    max_age_s = 0.25      # a keyframe newer than the last level takes that level only if it is this recent


class Consistency:
    def __init__(self, params=None):
        self.p = params or Params()
        self.samples = {}                  # (robot, anchor) -> [stamps], [dBm], level at 1 m
        self.kf = {}                       # robot -> {keyframe: {anchor: (d_low, d_high)}}
        self.count = dict(keyframes=0, without_level=0, below_floor=0, cells=0, cells_removed=0, verifications_skipped=0,
                          hypotheses=0, hypotheses_rejected=0)

    # ---------------------------------------------------------------- in

    def sample(self, robot, anchor, stamp, dbm, level_1m):
        t, v, _ = self.samples.setdefault((robot, anchor), ([], [], level_1m))
        if t and stamp <= t[-1]:
            return
        t.append(float(stamp)); v.append(float(dbm))

    def level(self, robot, anchor, stamp):
        t, v, _ = self.samples[(robot, anchor)]
        i = bisect.bisect_left(t, stamp)
        if i == len(t):
            return v[-1] if t and stamp - t[-1] <= self.p.max_age_s else None
        if i == 0:
            return v[0] if t[0] - stamp <= self.p.max_age_s else None
        if t[i] - t[i - 1] > 2.0:          # a hole in the levels: no interpolation across it
            return None
        w = (stamp - t[i - 1]) / (t[i] - t[i - 1])
        return v[i - 1] * (1.0 - w) + v[i] * w

    def keyframe(self, robot, key, stamp):
        """Note a keyframe's distance interval to each anchor from the levels around its time; what was noted."""
        p, out = self.p, {}
        spread = 10.0 ** (p.sigma_db / (10.0 * p.exponent))
        for (r, anchor), (_, _, level_1m) in self.samples.items():
            if r != robot:
                continue
            dbm = self.level(robot, anchor, stamp)
            if dbm is None:
                continue
            if dbm < p.floor_dbm:
                self.count["below_floor"] += 1
                continue
            d = 10.0 ** ((level_1m - dbm) / (10.0 * p.exponent))
            out[anchor] = (d / spread, d * spread, dbm)
        self.kf.setdefault(robot, {})[key] = out
        self.count["keyframes"] += 1
        self.count["without_level"] += not out
        return out

    # ---------------------------------------------------------------- the rules

    def gap(self, ra, a, rb, b):
        """Least difference of the two keyframes' anchor distances (m) the levels allow; None: no statement."""
        A, B = self.kf.get(ra, {}).get(a), self.kf.get(rb, {}).get(b)
        if not A or not B:
            return None
        g = [max(0.0, A[n][0] - B[n][1], B[n][0] - A[n][1]) for n in A if n in B]
        return max(g) if g else None

    def cell(self, ra, a, rb, b):
        g = self.gap(ra, a, rb, b)
        return g is None or g <= self.p.reach_m + self.p.margin_m

    def cells(self, robot, key, other, keys):
        """Which of robot ``other``'s keyframes ``keys`` may share an affinity cell with ``robot``'s ``key``."""
        ok = np.ones(len(keys), dtype=bool)
        A, B = self.kf.get(robot, {}).get(key), self.kf.get(other, {})
        if not A or not len(keys):
            return ok
        for n, (lo, hi, _) in A.items():
            iv = np.array([B.get(k, {}).get(n, (-np.inf, np.inf, 0.0))[:2] for k in keys], dtype=float).reshape(-1, 2)
            ok &= np.maximum(lo - iv[:, 1], iv[:, 0] - hi) <= self.p.reach_m + self.p.margin_m
        return ok

    def hypothesis(self, ra, a, rb, b, T):
        """A hypothesis between two keyframes, ``T`` their relative transform: (consistent, what was compared)."""
        g = self.gap(ra, a, rb, b)
        s = float(np.linalg.norm(np.asarray(T)[:3, 3]))
        self.count["hypotheses"] += 1
        allowed = s + self.p.margin_m + self.p.hypothesis_error_m
        ok = g is None or g <= allowed
        self.count["hypotheses_rejected"] += not ok
        note = dict(separation_m=s, gap_m=g, allowed_m=allowed)
        if g is not None:
            A, B = self.kf[ra][a], self.kf[rb][b]
            n = max((n for n in A if n in B), key=lambda n: max(0.0, A[n][0] - B[n][1], B[n][0] - A[n][1]))
            f = 10.0 ** (self.p.sigma_db / (10.0 * self.p.exponent))
            note.update(anchor=n, level_dbm=[A[n][2], B[n][2]], anchor_distance_m=[A[n][0] * f, B[n][0] * f])
        return ok, note
