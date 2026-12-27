# SKiD-SLAM++: a join only with a teammate that is near, SKID_JOIN_CLOSE=on (default off: this module is not loaded).
"""Scans cannot tell two places apart that look the same: two streets of one town, turned by 90 or 180 degrees, passed fit,
dense check, level gate and PCM (several of them agree with one another) and joined two robots 100 m off.  So, while two
robots are not in one map, a registration between them counts only if something other than the scans speaks for it:

  close    the level (dBm) this robot measures of the teammate's radio is at least the one of NEAR_M in the open: median of the
           last 5 samples, for HOLD_S without a gap of MAX_GAP_S. NEAR_M is where two robots count as meeting
           (SKID_MEET_MATE_PROXIMITY_M of the profiles); an attempt is asked for much nearer (merge/close_pair.hpp)
  not far  the registration does not put the two robots, where they are now, further apart than that level allows.
           One-sided: rock and walls only weaken a level, so a strong one proves nearness and a weak one proves nothing;
           what can strengthen it is a second path, by UP_DB at most
  recent   both keyframes lie on the last PATH_M m of their robot's path

A pair of two teammates has no level here: it does not count before both are in the map through a pair of this robot.
After the join nothing changes.  The level only has to fall with distance: rock and walls lower it, which delays a join."""
import collections
import math

import numpy as np


class Params:
    near_m = 30.0               # -57.6 dBm at 2.412 GHz and 12 dBm
    hold_s = 3.0
    max_gap_s = 3.0
    samples = 5
    up_db = 6.0                 # two paths of equal strength in phase
    slack_m = 2.6               # 2 m a right registration may be off + odometry + time offset
    path_m = 20.0


class Near:
    def __init__(self, worker, params=None):
        self.w, self.p = worker, params or Params()
        self.s = {}                             # teammate -> [levels, last stamp, median, close since]

    def sample(self, mate, stamp, dbm, level_1m):
        p = self.p
        if not (math.isfinite(stamp) and math.isfinite(dbm)):
            return
        s = self.s.setdefault(mate, dict(v=collections.deque(maxlen=p.samples), t=-math.inf, median=-math.inf, since=None))
        if stamp <= s["t"]:
            return
        if stamp - s["t"] > p.max_gap_s:
            s["v"].clear()
            s["since"] = None
        s["v"].append(float(dbm))
        s["t"], s["median"], s["level_1m"] = float(stamp), float(np.median(s["v"])), float(level_1m)
        if s["median"] < s["level_1m"] - 20 * math.log10(p.near_m):
            s["since"] = None
        elif s["since"] is None:
            s["since"] = float(stamp)

    def close(self, r, s, now):
        """The median level if robots ``r`` and ``s`` are close at ``now``, else None."""
        me = self.w.names[0]
        q = self.s.get(s if r == me else r if s == me else None)
        if q is None or q["since"] is None or q["t"] - q["since"] < self.p.hold_s or now - q["t"] > self.p.max_gap_s:
            return None
        return q["median"]

    def recent(self, r, k):
        """Keyframe ``k`` lies on the last path_m m of robot r's path."""
        side = self.w.srv.side[r]
        i = side.keys.index(k) if k in side.keys else len(side.keys)
        P = np.array([side.X[x][:3, 3] for x in side.keys[i:]] or [side.X[k][:3, 3]])
        kept = [P[0]]                           # as commergepp_meet.thin: a standing robot adds no path
        for q in P[1:]:
            if np.linalg.norm(q - kept[-1]) >= 0.3:
                kept.append(q)
        return float(np.sum(np.linalg.norm(np.diff(np.array(kept), axis=0), axis=1))) <= self.p.path_m + 0.3

    def limit_db(self, d):
        p = self.p
        return p.up_db + 20 * math.log10((d + p.slack_m) / d)

    def check(self, c, now):
        """(counts, what was looked at) for the registration ``c``."""
        srv, r, s = self.w.srv, c.ra, c.rb
        level = getattr(c, "near_dbm", None)    # noted at the attempt; the scans for the dense check take a while
        if level is None:
            level = self.close(r, s, now)
        if level is None:
            return False, dict(reason="not_close")
        if not (self.recent(r, c.a) and self.recent(s, c.b)):
            return False, dict(reason="old_keyframes", median_dbm=round(level, 2))
        pa, pb = (srv.side[x].X[srv.side[x].keys[-1]][:3, 3] for x in (r, s))
        d = max(1.0, float(np.linalg.norm(c.H[:3, :3] @ pb + c.H[:3, 3] - pa)))
        q = self.s[s if r == self.w.names[0] else r]
        implied = q["level_1m"] - 20 * math.log10(d)
        note = dict(median_dbm=round(level, 2), implied_m=round(d, 2), implied_dbm=round(implied, 2), limit_db=round(self.limit_db(d), 2))
        return level - implied <= self.limit_db(d), dict(note, reason="further_than_level")
